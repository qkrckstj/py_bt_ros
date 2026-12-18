// Standalone geometry planner. No ROS node, controller client or hardware output.
#include <moveit/planning_scene/planning_scene.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <geometric_shapes/shapes.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace ob = ompl::base;
namespace og = ompl::geometric;
using Pose = std::array<double, 6>; // degrees, encoder convention, no +/-180 wrap
constexpr double rad = 3.14159265358979323846 / 180.;
const std::array<std::string, 6> names{
    "joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"};

double distance(const Pose& a, const Pose& b) {
    double d = 0;
    for (size_t j = 0; j < a.size(); ++j) d = std::max(d, std::abs(a[j]-b[j]));
    return d;
}

Pose between(const Pose& a, const Pose& b, double t) {
    Pose p;
    for (size_t j = 0; j < p.size(); ++j) p[j] = a[j] + t*(b[j]-a[j]);
    return p;
}

Pose values(const ob::State* state) {
    Pose p;
    std::copy_n(state->as<ob::RealVectorStateSpace::StateType>()->values, 6, p.begin());
    return p;
}


#include <sstream>
// One request at a time. Reuse only the immutable robot description.
static void check(const moveit::core::RobotModelPtr& model, const Pose& start, const Pose& goal) {
    planning_scene::PlanningScene scene(model);
    for (int i = 0; i <= 7; ++i) {
        auto* link = model->getLinkModel("link" + std::to_string(i));
        if (!link || link->getShapes().empty()) throw std::runtime_error("incomplete arm geometry");
    }
    Eigen::Isometry3d plane = Eigen::Isometry3d::Identity();
    plane.translation().z() = -.051;
    scene.getWorldNonConst()->addToObject("mount_surface", plane,
        std::make_shared<shapes::Box>(2., 2., .1), Eigen::Isometry3d::Identity());
    scene.getAllowedCollisionMatrixNonConst().setEntry("link0", "mount_surface", true);
    moveit::core::RobotState robot(model);
    robot.setToDefaultValues();
    // Position-mode Dynamixels use a signed angle around encoder tick 2048.
    constexpr double tick = 360./4096.;
    Pose low{-360., (831-2048)*tick, (1025-2048)*tick, -2047*tick, -2047*tick, -360.};
    Pose high{360., (3128-2048)*tick, (3139-2048)*tick, 2046*tick, 2046*tick, 360.};
    for (size_t j = 0; j < start.size(); ++j) {
        if (goal[j] < low[j]-1e-6 || goal[j] > high[j]+1e-6 ||
            start[j] < low[j]-2 || start[j] > high[j]+2)
            throw std::runtime_error("outside supported motor range: " + names[j]);
    }
    // Modelled and sensor-reported angles can differ slightly at an encoder end stop.
    // Depart inwards only; random samples stay within the command interval.
    auto setPose = [&](const Pose& p) {
        for (size_t j=0;j<p.size();++j) robot.setVariablePosition(names[j],p[j]*rad);
        robot.update();
    };
    auto lowest = [&](const Pose& p) {
        setPose(p);
        double z = std::numeric_limits<double>::infinity();
        for (int l=1; l<=7; ++l) {
            const auto* link = model->getLinkModel("link"+std::to_string(l));
            for (size_t k=0;k<link->getShapes().size();++k) {
                const auto* mesh=dynamic_cast<const shapes::Mesh*>(link->getShapes()[k].get());
                if (!mesh || !mesh->vertex_count) throw std::runtime_error("expected OMX collision mesh");
                const auto& t=robot.getCollisionBodyTransform(link,k);
                for (unsigned int v=0;v<mesh->vertex_count;++v) {
                    const auto xyz=Eigen::Map<const Eigen::Vector3d>(mesh->vertices+3*v);
                    z=std::min(z,t.linear().row(2).dot(xyz)+t.translation().z());
                }
            }
        }
        return z;
    };
    // The actual chassis/deck outline is not registered in this arm frame.
    // If a real starting arm extends below its mount beside the base, withdraw
    // at fixed yaw and grip. Never plan a further descent below the initial tip.
    const double entryZ = lowest(start);
    const bool lowEntry = entryZ < -.001;
    if (lowEntry) {
        scene.getWorldNonConst()->removeObject("mount_surface");
        plane.translation().z() = entryZ-.051;
        scene.getWorldNonConst()->addToObject("mount_surface", std::make_shared<shapes::Box>(2.,2.,.1),plane);
    }
    auto valid = [&](const Pose& p) {
        for (size_t j=0; j<p.size(); ++j) {
            if (p[j]<std::min(low[j],start[j])-1e-6 || p[j]>std::max(high[j],start[j])+1e-6)
                return false;
            robot.setVariablePosition(names[j],p[j]*rad);
        }
        robot.update();
        return robot.satisfiesBounds(1e-6) && !scene.isStateColliding(robot);
    };
    auto clear = [&](const Pose& a, const Pose& b) {
        int samples = std::max(1, int(std::ceil(distance(a,b)))); // at most one degree per joint
        for (int i=0; i<=samples; ++i) if (!valid(between(a,b,double(i)/samples))) return false;
        return true;
    };
    auto requireValid = [&](const Pose& pose, const std::string& label) {
        if (valid(pose)) return;
        collision_detection::CollisionRequest request;
        collision_detection::CollisionResult result;
        request.contacts = true;
        request.max_contacts = 12;
        scene.checkCollision(request, result, robot);
        for (const auto& entry : result.contacts)
            std::cerr << "contact: " << entry.first.first << " / " << entry.first.second << '\n';
        throw std::runtime_error(label + " violates model bounds or collides");
    };
    requireValid(start, "start pose");
    requireValid(goal, "target");
    auto held = [&](const Pose& a, const Pose& b) {
        return std::abs(a[0]-b[0])<=1. && std::abs(a[5]-b[5])<=1.;
    };
    // Check each actual executed straight segment too. This prevents a changed
    // encoder start from authorizing a sweep below the original mount plane.
    if (lowEntry && !held(start,goal))
        throw std::runtime_error("lift before rotating the base or changing grip");

    if (!clear(start,goal)) throw std::runtime_error("measured segment is obstructed");
}
int main(int argc,char** argv) try {
    if (argc!=3) throw std::runtime_error("expected URDF and SRDF");
    auto urdf = urdf::parseURDFFile(argv[1]);
    auto srdf = std::make_shared<srdf::Model>();
    if (!urdf || !srdf->initFile(*urdf, argv[2])) throw std::runtime_error("cannot read OMX model");
    auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);

    std::string line;
    while (std::getline(std::cin,line)) {
        std::istringstream in(line);
        Pose a{},b{};
        for (auto p : {&a,&b})
            for (double& x : *p)
                if (!(in >> x) || !std::isfinite(x)) throw std::runtime_error("invalid joint");
        std::string extra;
        if (in >> extra) throw std::runtime_error("extra joint");
        check(model,a,b);
        std::cout << "FIRE_LINE_OK" << std::endl;
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr << "OMX planner: " << e.what() << std::endl;
    return 1;
}
