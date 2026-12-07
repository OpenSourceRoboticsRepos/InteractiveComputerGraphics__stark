// OSRR replication driver for STARK (ICRA 2024).
//
// 1. Re-uses the upstream example scenes (examples/main.cpp is #included unchanged,
//    its main() renamed) so each can be run by name with wall-clock timing.
// 2. Adds two quantitative friction benchmarks with analytic references:
//    - grasp_sweep:   the paper's two-finger gripper squeezing a soft FEM cube with a
//                     capped press force F per finger, then gravity on. Analytic:
//                     sticks iff 2*mu*F >= m*g, otherwise a = g - 2*mu*F/m.
//    - incline_sweep: rigid box on a fixed rigid slope (rigid-rigid IPC contact).
//                     Analytic: sticks iff mu >= tan(theta), otherwise
//                     a = g*(sin(theta) - mu*cos(theta)).
//
// Usage: stark_replication <scene> [args]   (stark_replication list)

#include <iostream>
#include <fstream>
#include <chrono>
#include <cmath>
#include <map>
#include <functional>
#include <omp.h>
#include <fmt/format.h>

#include <stark>
#include "rb_constraint_test_scenes.h"

#define main stark_upstream_examples_main
#include "main.cpp"
#undef main

static int g_threads = -1;

static stark::Settings base_settings(const std::string& name)
{
	stark::Settings s;
	s.output.simulation_name = name;
	s.output.output_directory = OUTPUT_PATH + "/" + name;
	s.output.codegen_directory = OUTPUT_PATH + "/codegen";
	if (g_threads > 0) s.execution.n_threads = g_threads;
	return s;
}

// Least squares fit x(t) = c0 + c1 t + 0.5 a t^2, returns a
static double fit_acc(const std::vector<double>& t, const std::vector<double>& x)
{
	Eigen::MatrixXd A(t.size(), 3);
	Eigen::VectorXd b(t.size());
	for (size_t i = 0; i < t.size(); i++) { A(i, 0) = 1.0; A(i, 1) = t[i]; A(i, 2) = 0.5 * t[i] * t[i]; b(i) = x[i]; }
	if (t.size() < 4) return NAN;
	Eigen::VectorXd c = A.colPivHouseholderQr().solve(b);
	return c(2);
}

// Least squares slope of v(t)
static double fit_slope(const std::vector<double>& t, const std::vector<double>& v)
{
	if (t.size() < 3) return NAN;
	double n = t.size(), st = 0, sv = 0, stt = 0, stv = 0;
	for (size_t i = 0; i < t.size(); i++) { st += t[i]; sv += v[i]; stt += t[i] * t[i]; stv += t[i] * v[i]; }
	return (n * stv - st * sv) / (n * stt - st * st);
}

struct BenchRow { std::string name; double mu; double analytic_a; double sim_a; double disp; double v_end; double v_creep_ana; double wall; int steps; bool stick_expected; bool pass; };
static std::string tag() { const char* e = std::getenv("STARK_TAG"); return e ? std::string(e) : std::string(); }

// ---------------------------------------------------------------- gripper
static BenchRow grasp_case(double mu, int n, double t_hold)
{
	const std::string name = "grasp_mu_" + std::to_string(mu).substr(0, 4) + tag();
	stark::Settings settings = base_settings(name);
	const double t_squeeze = 1.0, t_ramp = 0.5;
	const double t_end = t_squeeze + t_ramp + t_hold;
	settings.execution.end_simulation_time = t_end;
	settings.simulation.gravity = { 0.0, 0.0, 0.0 };
	settings.output.fps = 20;
	if (const char* e = std::getenv("STARK_MAX_DT")) settings.simulation.max_time_step_size = std::atof(e);
	stark::Simulation simulation(settings);

	// Same parameters as upstream examples/main.cpp::simple_grasp()
	double d = 0.2, hd = d / 2.0, gap = 0.02, mass = 1.0, g = 10.0, pressure = 10.0;
	simulation.interactions->contact->set_global_params(
		stark::EnergyFrictionalContact::GlobalParams()
		.set_default_contact_thickness(0.001)
		.set_friction_stick_slide_threshold(0.001)
		.set_min_contact_stiffness(1e7));
	stark::Volume::Params obj_params = stark::Volume::Params::Soft_Rubber();
	obj_params.inertia.density = mass / std::pow(d, 3);
	obj_params.strain.elasticity_only = true;
	obj_params.strain.youngs_modulus = 2e3;
	auto [V_obj, T_obj, obj] = simulation.presets->deformables->add_volume_grid("deformable", { d, d, d }, { n, n, n }, obj_params);
	auto [V_hand, C_hand, H_hand] = simulation.presets->rigidbodies->add_box("hand", mass, { 3 * d, 3 * d, 3 * d });
	H_hand.rigidbody.set_translation({ 0.0, -(3 * hd + hd + gap), 0.0 });
	const Eigen::Vector3d fs = { 0.5 * d, 2 * d, 2 * d };
	auto [V_lf, C_lf, H_lf] = simulation.presets->rigidbodies->add_box("fingers", mass, fs);
	H_lf.rigidbody.set_translation({ -(hd + 0.5 * hd + gap), -gap, 0.0 });
	auto [V_rf, C_rf, H_rf] = simulation.presets->rigidbodies->add_box("fingers", mass, fs);
	H_rf.rigidbody.set_translation({ (hd + 0.5 * hd + gap), -gap, 0.0 });
	simulation.interactions->contact->disable_collision(H_hand.contact, H_lf.contact);
	simulation.interactions->contact->disable_collision(H_hand.contact, H_rf.contact);
	simulation.rigidbodies->add_constraint_fix(H_hand.rigidbody);
	simulation.rigidbodies->add_constraint_prismatic_press(H_hand.rigidbody, H_lf.rigidbody, Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), 1.0, 0.5 * pressure);
	simulation.rigidbodies->add_constraint_prismatic_press(H_hand.rigidbody, H_rf.rigidbody, Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), -1.0, 0.5 * pressure);
	simulation.interactions->contact->set_friction(H_lf.contact, obj.contact, mu);
	simulation.interactions->contact->set_friction(H_rf.contact, obj.contact, mu);
	simulation.add_time_event(t_squeeze, t_squeeze + t_ramp, [&](double t) {
		simulation.set_gravity({ 0.0, 0.0, stark::blend(0.0, -g, t_squeeze, t_squeeze + t_ramp, t, stark::BlendType::Linear) });
	});

	auto centroid_z = [&]() { double z = 0; for (int i = 0; i < obj.point_set.size(); i++) z += obj.point_set.get_position(i).z(); return z / obj.point_set.size(); };
	auto mean_vz = [&]() { double v = 0; for (int i = 0; i < obj.point_set.size(); i++) v += obj.point_set.get_velocity(i).z(); return v / obj.point_set.size(); };
	std::ofstream traj(OUTPUT_PATH + "/" + name + "_traj.csv");
	traj << "t,z_centroid,vz_mean,left_finger_x,right_finger_x\n";
	std::vector<double> ts, vs, t_all, z_all;
	const double z0 = centroid_z();
	double z_hold0 = NAN;
	auto w0 = std::chrono::steady_clock::now();
	int steps = 0;
	simulation.run([&]() {
		steps++;
		double t = simulation.get_time();
		double z = centroid_z(), vz = mean_vz();
		t_all.push_back(t); z_all.push_back(z);
		traj << t << "," << z << "," << vz << "," << H_lf.rigidbody.get_translation().x() << "," << H_rf.rigidbody.get_translation().x() << "\n";
		if (t >= t_squeeze + t_ramp) {
			if (std::isnan(z_hold0)) z_hold0 = z;
			if (z0 - z < 0.15) { ts.push_back(t); vs.push_back(vz); }  // object still between the finger pads
		}
	});
	double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
	double a_sim = -fit_slope(ts, vs);  // downward acceleration from the mean vertex velocity
	double a_ana = std::max(0.0, g - 2.0 * mu * 0.5 * pressure / mass);
	bool stick = a_ana == 0.0;
	double disp = std::isnan(z_hold0) ? NAN : z_hold0 - centroid_z();
	// Creep velocity: mean downward centroid velocity over the last 0.5 s (filters the elastic
	// vibration of the undamped soft cube that dominates instantaneous vertex velocities)
	double v_end = NAN;
	for (size_t i = 0; i < t_all.size(); i++) if (t_all[i] >= t_all.back() - 0.5) { v_end = (z_all[i] - z_all.back()) / (t_all.back() - t_all[i]); break; }
	// Stick: IPC smoothed friction allows creep below the stick/slide threshold eps_v = 1 mm/s
	bool pass = stick ? (std::abs(a_sim) < 0.1 && std::abs(v_end) < 2e-3) : (std::abs(a_sim - a_ana) < 0.15 * a_ana + 0.05);
	// C0 IPC friction (STARK default): below eps_v the friction force is linear in slip velocity,
	// so a stuck object creeps at v = eps_v * (needed friction / max friction).
	const double v_creep = stick ? 0.001 * (mass * g) / (2.0 * mu * 0.5 * pressure) : NAN;
	return { name, mu, a_ana, a_sim, disp, v_end, v_creep, wall, steps, stick, pass };
}

// ---------------------------------------------------------------- incline
static BenchRow incline_case(double mu, double theta_deg, double t_end)
{
	const std::string name = "incline_mu_" + std::to_string(mu).substr(0, 4) + tag();
	stark::Settings settings = base_settings(name);
	settings.execution.end_simulation_time = t_end;
	settings.output.fps = 20;
	if (const char* e = std::getenv("STARK_MAX_DT")) settings.simulation.max_time_step_size = std::atof(e);
	const double g = 9.81;
	settings.simulation.gravity = { 0.0, 0.0, -g };
	stark::Simulation simulation(settings);
	const double thickness = 0.001;
	simulation.interactions->contact->set_global_params(
		stark::EnergyFrictionalContact::GlobalParams()
		.set_default_contact_thickness(thickness)
		.set_friction_stick_slide_threshold(0.001)
		.set_min_contact_stiffness(1e7));

	const double th = theta_deg * M_PI / 180.0;
	const Eigen::Vector3d n(0.0, -std::sin(th), std::cos(th));   // slope normal (rotation about +X)
	const Eigen::Vector3d down(0.0, -std::cos(th), -std::sin(th)); // down-slope direction
	auto [Vp, Cp, Hp] = simulation.presets->rigidbodies->add_box("slope", 100.0, { 1.0, 4.0, 0.1 });
	Hp.rigidbody.set_rotation(theta_deg, Eigen::Vector3d::UnitX());
	Hp.rigidbody.set_translation(-0.05 * n);
	simulation.rigidbodies->add_constraint_fix(Hp.rigidbody);
	const double s = 0.1;
	auto [Vb, Cb, Hb] = simulation.presets->rigidbodies->add_box("box", 1.0, s);
	Hb.rigidbody.set_rotation(theta_deg, Eigen::Vector3d::UnitX());
	Hb.rigidbody.set_translation((0.5 * s + 2.5 * thickness) * n);
	simulation.interactions->contact->set_friction(Hp.contact, Hb.contact, mu);

	std::vector<double> ts, xs;
	const Eigen::Vector3d x0 = Hb.rigidbody.get_translation();
	auto w0 = std::chrono::steady_clock::now();
	int steps = 0;
	simulation.run([&]() {
		steps++;
		double t = simulation.get_time();
		if (t > 0.1) { ts.push_back(t); xs.push_back((Hb.rigidbody.get_translation() - x0).dot(down)); }
	});
	double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
	double a_sim = fit_acc(ts, xs);
	double a_ana = std::max(0.0, g * (std::sin(th) - mu * std::cos(th)));
	bool stick = a_ana == 0.0;
	double disp = (Hb.rigidbody.get_translation() - x0).dot(down);
	double v_end = Hb.rigidbody.get_velocity().dot(down);
	bool pass = stick ? (std::abs(a_sim) < 0.1 && std::abs(v_end) < 2e-3) : (std::abs(a_sim - a_ana) < 0.1 * a_ana + 0.05);
	const double v_creep = stick ? 0.001 * std::tan(th) / mu : NAN;
	return { name, mu, a_ana, a_sim, disp, v_end, v_creep, wall, steps, stick, pass };
}

static int print_rows(const std::string& title, const std::vector<BenchRow>& rows, const std::string& csv)
{
	std::ofstream f(csv);
	f << "case,mu,analytic_acc,sim_acc,displacement_m,v_end_m_s,v_creep_analytic_m_s,stick_expected,wall_s,time_steps,pass\n";
	std::cout << "\n=== " << title << " ===\n";
	std::cout << fmt::format("{:<22} {:>5} {:>11} {:>9} {:>9} {:>11} {:>11} {:>7} {:>8} {:>6} {:>5}\n", "case", "mu", "a_analytic", "a_sim", "disp[m]", "v_end[m/s]", "v_creep_ana", "regime", "wall[s]", "steps", "ok");
	int fails = 0;
	for (auto& r : rows) {
		std::cout << fmt::format("{:<22} {:>5.2f} {:>11.4f} {:>9.4f} {:>9.4f} {:>11.5f} {:>11.5f} {:>7} {:>8.1f} {:>6} {:>5}\n", r.name, r.mu, r.analytic_a, r.sim_a, r.disp, r.v_end, r.v_creep_ana, r.stick_expected ? "stick" : "slide", r.wall, r.steps, r.pass ? "PASS" : "FAIL");
		f << fmt::format("{},{},{},{},{},{},{},{},{},{},{}\n", r.name, r.mu, r.analytic_a, r.sim_a, r.disp, r.v_end, r.v_creep_ana, r.stick_expected, r.wall, r.steps, r.pass);
		if (!r.pass) fails++;
	}
	std::cout << "[bench] " << title << ": " << rows.size() - fails << "/" << rows.size() << " cases PASS" << std::endl;
	return fails;
}

int main(int argc, char** argv)
{
	if (const char* e = std::getenv("STARK_OUTPUT")) OUTPUT_PATH = e;
	if (const char* e = std::getenv("STARK_THREADS")) g_threads = std::atoi(e);
	std::cout << "[stark_replication] omp_get_max_threads=" << omp_get_max_threads() << " STARK_THREADS=" << g_threads << " output=" << OUTPUT_PATH << std::endl;

	std::map<std::string, std::function<void()>> upstream = {
		{"rb_constraints_all", rb_constraints_all}, {"hanging_net", hanging_net}, {"hanging_cloth", hanging_cloth},
		{"hanging_deformable_box", hanging_deformable_box}, {"attachments", attachments},
		{"quasistatic_column_extrusion", quasistatic_column_extrusion}, {"hanging_box_with_composite_material", hanging_box_with_composite_material},
		{"deformable_and_rigid_collisions", deformable_and_rigid_collisions}, {"spinning_box_cloth", spinning_box_cloth},
		{"simple_grasp", simple_grasp}, {"twisting_cloth", twisting_cloth}, {"magnetic_deformables_implicit", magnetic_deformables_implicit},
		{"all_upstream", [] { stark_upstream_examples_main(); }},
	};
	std::string scene = argc > 1 ? argv[1] : "list";
	if (scene == "list") {
		std::cout << "upstream scenes:"; for (auto& [k, v] : upstream) std::cout << " " << k; std::cout << "\nbenchmarks: grasp_sweep [n] [t_hold] [mu...], incline_sweep [theta_deg] [t_end] [mu...]\n";
		return 0;
	}
	if (upstream.count(scene)) {
		auto w0 = std::chrono::steady_clock::now();
		upstream[scene]();
		double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
		std::cout << fmt::format("[scene] {} finished, wall {:.1f} s", scene, wall) << std::endl;
		return 0;
	}
	if (scene == "grasp_sweep") {
		int n = argc > 2 ? std::atoi(argv[2]) : 5;
		double t_hold = argc > 3 ? std::atof(argv[3]) : 1.0;
		std::vector<double> mus; for (int i = 4; i < argc; i++) mus.push_back(std::atof(argv[i]));
		if (mus.empty()) mus = { 0.8, 0.9, 0.95, 1.05, 1.2 };
		std::vector<BenchRow> rows; for (double mu : mus) rows.push_back(grasp_case(mu, n, t_hold));
		return print_rows("gripper stick/slip (m=1 kg, g=10, press 5 N per finger; threshold mu=1)", rows, OUTPUT_PATH + "/grasp_sweep" + tag() + ".csv") ? 1 : 0;
	}
	if (scene == "incline_sweep") {
		double theta = argc > 2 ? std::atof(argv[2]) : 30.0;
		double t_end = argc > 3 ? std::atof(argv[3]) : 1.0;
		std::vector<double> mus; for (int i = 4; i < argc; i++) mus.push_back(std::atof(argv[i]));
		if (mus.empty()) mus = { 0.2, 0.4, 0.55, 0.6, 0.8 };
		std::vector<BenchRow> rows; for (double mu : mus) rows.push_back(incline_case(mu, theta, t_end));
		return print_rows(fmt::format("inclined plane theta={} deg (tan={:.4f})", theta, std::tan(theta * M_PI / 180.0)), rows, OUTPUT_PATH + "/incline_sweep" + tag() + ".csv") ? 1 : 0;
	}
	std::cerr << "unknown scene " << scene << std::endl;
	return 2;
}
