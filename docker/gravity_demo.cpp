// Gravity-constrained (4-DOF) vs. unconstrained (6-DOF) point-to-plane ICP.
//
// Replication demo for "Gravity-constrained point cloud registration"
// (Kubelka, Vaidis, Pomerleau, IROS 2022), whose method is implemented in
// libpointmatcher as PointToPlaneErrorMinimizer{force4DOF: 1}.
//
// Usage: gravity_demo <icp_config.yaml> <reference.vtk> [<second_scan.vtk>]
//
// Synthetic part: the reading is the reference scan moved by a known
// ground-truth pose (roll, pitch, yaw, t), subsampled and corrupted with noise.
// The initial guess carries the exact roll/pitch (as an IMU gravity vector
// would) but zero yaw and translation. Both minimizers are run from the same
// guess; errors are measured against the ground truth.
// Real part (optional): registers two consecutive scans with both minimizers.

#include "pointmatcher/PointMatcher.h"
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <iomanip>

using PM = PointMatcher<float>;
using DP = PM::DataPoints;
using TP = PM::TransformationParameters;

static const double RAD2DEG = 180.0 / M_PI;

static TP makePose(double roll, double pitch, double yaw, double x, double y, double z)
{
	Eigen::Matrix3f R = (Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()) *
	                     Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
	                     Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX())).toRotationMatrix();
	TP T = TP::Identity(4, 4);
	T.topLeftCorner(3, 3) = R;
	T(0, 3) = x; T(1, 3) = y; T(2, 3) = z;
	return T;
}

struct Err {
	double rot;
	double tilt;
	double trans;
};

// Thrown when the ICP config lacks the force4DOF switch the demo toggles.
struct ConfigError : std::runtime_error {
	using std::runtime_error::runtime_error;
};

static Err poseError(const TP& est, const TP& gt)
{
	Eigen::Matrix3f Re = est.topLeftCorner(3, 3);
	Eigen::Matrix3f Rg = gt.topLeftCorner(3, 3);
	Eigen::AngleAxisf d(Re.transpose() * Rg);
	// tilt error = angle between the estimated and true gravity (z) axes
	Eigen::Vector3f ze = Re.transpose() * Eigen::Vector3f::UnitZ();
	Eigen::Vector3f zg = Rg.transpose() * Eigen::Vector3f::UnitZ();
	double c = std::max(-1.0f, std::min(1.0f, ze.dot(zg)));
	Err e;
	e.rot = std::fabs(d.angle()) * RAD2DEG;
	e.tilt = std::acos(c) * RAD2DEG;
	e.trans = (est.topRightCorner(3, 1) - gt.topRightCorner(3, 1)).norm();
	return e;
}

static DP makeReading(const DP& ref, const TP& Tgt, double keepRatio, double noise, unsigned seed)
{
	// Fixed-seed PRNG on purpose: it only subsamples and adds synthetic noise to a
	// test point cloud, and the demo must be deterministic. Not security-relevant.
	std::mt19937 rng(seed); // NOSONAR (cpp:S2245)
	std::uniform_real_distribution<float> U(0.f, 1.f);
	std::normal_distribution<float> N(0.f, noise);
	// reading expressed in the sensor frame: p_read = Tgt^-1 * p_ref
	PM::Matrix moved = Tgt.inverse() * ref.features;
	std::vector<int> keep;
	for (int i = 0; i < moved.cols(); ++i)
		if (U(rng) < keepRatio) keep.push_back(i);
	PM::Matrix f(4, keep.size());
	for (size_t j = 0; j < keep.size(); ++j) {
		f.col(j) = moved.col(keep[j]);
		for (int k = 0; k < 3; ++k) f(k, j) += N(rng);
		f(3, j) = 1.f;
	}
	return DP(f, ref.featureLabels);
}

static PM::ICP makeIcp(const std::string& yaml, bool force4DOF)
{
	std::string cfg = yaml;
	const std::string key = "force4DOF: 1";
	size_t p = cfg.find(key);
	if (p == std::string::npos) throw ConfigError("config has no 'force4DOF: 1'");
	if (!force4DOF) cfg.replace(p, key.size(), "force4DOF: 0");
	PM::ICP icp;
	std::istringstream in(cfg);
	icp.loadFromYaml(in);
	return icp;
}

static void printPose(const char* name, const TP& T)
{
	Eigen::Matrix3f R = T.topLeftCorner(3, 3);
	Eigen::Vector3f ypr = R.eulerAngles(2, 1, 0);
	std::cout << "  " << name << " yaw/pitch/roll [deg] = "
	          << ypr(0) * RAD2DEG << " / " << ypr(1) * RAD2DEG << " / " << ypr(2) * RAD2DEG
	          << "   t = [" << T(0, 3) << ", " << T(1, 3) << ", " << T(2, 3) << "]\n";
}

int main(int argc, char** argv)
{
	if (argc < 3) {
		std::cerr << "usage: " << argv[0] << " <config.yaml> <ref.vtk> [<scan2.vtk>]\n";
		return 2;
	}
	std::ifstream f(argv[1]);
	std::stringstream ss; ss << f.rdbuf();
	const std::string yaml = ss.str();
	const DP ref(DP::load(argv[2]));
	std::cout << std::fixed << std::setprecision(4);
	std::cout << "[demo] reference: " << argv[2] << " (" << ref.getNbPoints() << " pts)\n";

	struct Case {
		const char* name;
		double roll;
		double pitch;
		double yaw;
		double x;
		double y;
		double z;
		double keep;
		double noise;
	};
	const std::array<Case, 3> cases = {{
		{"A: 10deg yaw, 3/-2deg tilt, 1cm noise, 50% pts", 3, -2, 10, 0.5, 0.3, 0.1, 0.5, 0.01},
		{"B: 15deg yaw, 5/4deg tilt, 3cm noise, 20% pts", 5, 4, 15, 0.8, -0.4, 0.2, 0.2, 0.03},
		{"C: 20deg yaw, -6/5deg tilt, 5cm noise, 10% pts", -6, 5, 20, 1.0, 0.5, -0.2, 0.1, 0.05},
	}};
	bool pass = true;
	int idx = 0;
	for (const Case& c : cases) {
		const double d = M_PI / 180.0;
		TP Tgt = makePose(c.roll * d, c.pitch * d, c.yaw * d, c.x, c.y, c.z);
		// initial guess: exact gravity (roll/pitch), no yaw, no translation
		TP Tinit = makePose(c.roll * d, c.pitch * d, 0, 0, 0, 0);
		DP reading = makeReading(ref, Tgt, c.keep, c.noise, 42 + idx++);
		std::cout << "\n[demo] case " << c.name << " (reading " << reading.getNbPoints() << " pts)\n";
		Err e0 = poseError(Tinit, Tgt);
		std::cout << "  initial guess: rot err " << e0.rot << " deg, tilt err " << e0.tilt
		          << " deg, trans err " << e0.trans << " m\n";
		for (int m = 0; m < 2; ++m) {
			bool g = (m == 1);
			PM::ICP icp = makeIcp(yaml, g);
			TP T = icp(reading, ref, Tinit);
			Err e = poseError(T, Tgt);
			std::cout << "  " << (g ? "4-DOF (gravity)" : "6-DOF (free)   ")
			          << ": rot err " << e.rot << " deg, tilt err " << e.tilt
			          << " deg, trans err " << e.trans << " m\n";
			if (g && (e.tilt > 1e-3 || e.rot > 1.0 || e.trans > 0.10)) pass = false;
		}
	}

	if (argc > 3) {
		const DP scan2(DP::load(argv[3]));
		std::cout << "\n[demo] real consecutive scans: " << argv[3] << " -> " << argv[2]
		          << " (" << scan2.getNbPoints() << " pts), identity initial guess\n";
		for (int m = 0; m < 2; ++m) {
			bool g = (m == 1);
			PM::ICP icp = makeIcp(yaml, g);
			TP T = icp(scan2, ref);
			printPose(g ? "4-DOF:" : "6-DOF:", T);
		}
	}
	std::cout << "\n[demo] RESULT: " << (pass ? "PASS" : "FAIL") << "\n";
	return pass ? 0 : 1;
}
