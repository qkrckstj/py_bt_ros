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

int main(int argc, char** argv) try {
    if (argc != 15 && (argc != 16 || std::string(argv[15]) != "--check-line")) throw std::runtime_error("expected URDF, SRDF and two six-joint poses");
    Pose start, goal;
    for (int j = 0; j < 6; ++j) {
        start[j] = std::stod(argv[3+j]);
        goal[j] = std::stod(argv[9+j]);
        if (!std::isfinite(start[j]) || !std::isfinite(goal[j]))
            throw std::runtime_error("invalid joint feedback or goal");
    }
    auto urdf = urdf::parseURDFFile(argv[1]);
    auto srdf = std::make_shared<srdf::Model>();
    if (!urdf || !srdf->initFile(*urdf, argv[2])) throw std::runtime_error("cannot read OMX model");
    auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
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
    if (argc == 16 && lowEntry && !held(start,goal))
        throw std::runtime_error("lift before rotating the base or changing grip");
    if (argc == 16) {
        if (!clear(start,goal)) throw std::runtime_error("measured segment is obstructed");
        std::cout<<"FIRE_LINE_OK\n";
        return 0;
    }
    std::vector<Pose> prefix;
    if (lowEntry) {
        Pose lift=goal;
        lift[0]=start[0];
        lift[5]=start[5];
        if (lowest(lift) < .001)
            throw std::runtime_error("no raised clearance pose at this yaw and grip");
        prefix.push_back(start);
        if (!clear(start,lift)) {
            bool found=false;
            // Try retracting an individual pitch joint before completing the lift.
            for (int joint : {1,2,3}) {
                for (double fraction : {.3,.6,1.}) {
                    Pose mid=start;
                    mid[joint]+=fraction*(lift[joint]-start[joint]);
                    if (clear(start,mid) && clear(mid,lift)) {
                        prefix.push_back(mid);
                        found=true;
                        break;
                    }
                }
                if (found) break;
            }
            if (!found) throw std::runtime_error("no checked fixed-yaw lift from low pose");
        }
        start=lift;
        scene.getWorldNonConst()->removeObject("mount_surface");
        plane.translation().z()=-.051;
        scene.getWorldNonConst()->addToObject("mount_surface",std::make_shared<shapes::Box>(2.,2.,.1),plane);
        requireValid(start,"lifted arm");
        requireValid(goal,"target");
    }
    std::vector<Pose> route{start};
    if (goal[0]-start[0]>=100.) {
        for (double angle : {56.,119.}) {
            if (start[0]+5.<angle && angle<goal[0]) {
                Pose p=goal;
                p[0]=angle;
                route.push_back(p);
            }
        }
    }
    route.push_back(goal);
    auto routeClear = [&]() {
        for (size_t i=1; i<route.size(); ++i) if (!clear(route[i-1],route[i])) return false;
        return true;
    };
    if (!routeClear()) {
        route={start,goal};
        if (!routeClear()) {
            auto space=std::make_shared<ob::RealVectorStateSpace>(6);
            ob::RealVectorBounds bounds(6);
            for (size_t j=0;j<6;++j) {
                bounds.setLow(j,std::min(low[j],start[j]));
                bounds.setHigh(j,std::max(high[j],start[j]));
            }
            // Do not open or close the gripper beyond what the return itself requires.
            bounds.setLow(5,std::min(start[5],goal[5])-.0001);
            bounds.setHigh(5,std::max(start[5],goal[5])+.0001);
            space->setBounds(bounds);
            space->setLongestValidSegmentFraction(1./space->getMaximumExtent());
            og::SimpleSetup planner(space);
            planner.setStateValidityChecker([&](const ob::State* s){ return valid(values(s)); });
            ob::ScopedState<> a(space), b(space);
            for (int j=0;j<6;++j) { a[j]=start[j]; b[j]=goal[j]; }
            planner.setStartAndGoalStates(a,b);
            auto algorithm=std::make_shared<og::RRTConnect>(planner.getSpaceInformation());
            algorithm->setRange(20.);
            planner.setPlanner(algorithm);
            if (!planner.solve(8.) || !planner.haveExactSolutionPath())
                throw std::runtime_error("no exact collision-checked route");
            planner.simplifySolution(.5);
            route.clear();
            for (auto* s : planner.getSolutionPath().getStates()) route.push_back(values(s));
            if (route.empty() || distance(route.front(),start)>1e-5 || distance(route.back(),goal)>1e-5 || !routeClear())
                throw std::runtime_error("route failed final geometry check");
        }
    }
    route.insert(route.begin(),prefix.begin(),prefix.end());
    std::cout<<std::setprecision(14);
    for (size_t k=1;k<route.size();++k) {
        const auto& a=route[k-1];
        const auto& b=route[k];
        int parts=std::max(1,int(std::ceil(distance(a,b)/70.)));
        for(int i=1;i<=parts;++i) {
            const auto p=between(a,b,double(i)/parts);
            for(size_t j=0;j<p.size();++j)
                if(p[j]<low[j]-1e-6 || p[j]>high[j]+1e-6) throw std::runtime_error("stage outside motor range");
            std::cout<<"FIRE_STAGE";
            for(double x:p) std::cout<<' '<<x;
            std::cout<<'\n';
        }
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"FIRE planner: "<<e.what()<<'\n';
    return 1;
}
