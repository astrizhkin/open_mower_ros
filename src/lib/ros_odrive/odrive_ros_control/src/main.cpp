// ROS 2 (Jazzy) host of the ODrive ros_control side — hardware-ladder §5 step H3, brief
// h3-brief-2026-12-08.md §3.1/§3.2 (review carry-in C11: no std::terminate, and a start that
// cannot reach the hardware must fail loudly with a usable exit code).
//
// The ROS 1 host at base (`src/main.cpp`) linked the hardware class statically into this
// executable and handed it to `controller_manager::ControllerManager cm(&odrive, nh)` — the
// pluginlib route existed in the manifest but was never taken, as `README.md:22-34` records.
// Here it is the other way round: the executable contains no hardware class at all, the
// component is loaded by class name from the robot description
// (`description/odrive4x4.urdf`, `<plugin>odrive_ros_control_plugin/ODriveHardwareInterface</plugin>`)
// and the loop below is the modern ros_control order — `read` / `update` / `write` with the
// manager's own trigger clock — instead of the 50 Hz `ros::Rate` loop at base.
//
// Why the ResourceManager is built here and handed to the manager (the first constructor
// overload, `controller_manager.hpp:73-78`) rather than letting the manager build it from the
// URDF string: D5 (brief §1) requires that a missing CAN interface fails the *bring-up* fast
// rather than leaving a running node that never talks to anything. With the resource manager in
// hand, that is a check with a name — after construction every component must be in the ACTIVE
// primary state, and one that is not prints which one and exits 1, which is what `respawn=True`
// in `_odrive_can4x4.launch.py:33` then retries. The same clock handed to the resource manager
// is the one every component gets, which keeps the plugin's stamps on one time source.

#include <controller_manager/controller_manager.hpp>
#include <hardware_interface/resource_manager.hpp>
#include <hardware_interface/types/resource_manager_params.hpp>

#include <rclcpp/rclcpp.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <chrono>
#include <exception>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "lifecycle_msgs/msg/state.hpp"

namespace {

constexpr char kDefaultDescription[] = "description/odrive4x4.urdf";

std::string read_text_file(const std::string& path, const rclcpp::Logger& logger) {
    std::ifstream handle(path);
    if (!handle.is_open()) {
        RCLCPP_FATAL(logger, "robot description not readable: %s", path.c_str());
        return {};
    }
    std::stringstream buffer;
    buffer << handle.rdbuf();
    return buffer.str();
}

// The description is an argv option rather than a node parameter on purpose: the URDF has to
// exist before the node that would read a parameter from it, and an option keeps the shipped
// launch unchanged. argv[1] = an explicit path (the tier-2 gate points it at the mock twin in
// the same directory); with no argument the package's installed default is used.
std::string resolve_description_path(int argc, char** argv, const rclcpp::Logger& logger) {
    std::string path;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--ros-args") {
            break;  // everything after this belongs to rclcpp
        }
        if (!arg.empty() && arg[0] != '-') {
            path = arg;
            break;
        }
    }
    if (!path.empty()) {
        return path;
    }
    try {
        return ament_index_cpp::get_package_share_directory("odrive_ros_control") + "/" +
               kDefaultDescription;
    } catch (const std::exception& e) {
        RCLCPP_FATAL(logger, "cannot locate the installed description of odrive_ros_control: %s",
            e.what());
        return {};
    }
}

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const rclcpp::Logger logger = rclcpp::get_logger("odrive_ros_control_node");

    try {
        const std::string description_path = resolve_description_path(argc, argv, logger);
        if (description_path.empty()) {
            rclcpp::shutdown();
            return 1;
        }
        const std::string robot_description = read_text_file(description_path, logger);
        if (robot_description.empty()) {
            rclcpp::shutdown();
            return 1;
        }
        RCLCPP_INFO(logger, "robot description: %s", description_path.c_str());

        const auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        // One clock for the resource manager and therefore for every component it loads; the
        // manager built below takes the same clock from the manager it is handed.
        const auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
        const unsigned int update_rate = 50;   // the rate the ROS 1 host ran at (README.md:36-38)

        // Params rather than the (urdf, clock, logger, activate_all, rate) convenience
        // constructor, for one reason: the executor. Handing it over is what makes the framework
        // put each component's node into a spinning executor, and a component whose node is not
        // in one answers nothing - for this hardware that means the `sdo` service would sit
        // there unanswered.
        hardware_interface::ResourceManagerParams params;
        params.robot_description = robot_description;
        params.clock = clock;
        params.logger = logger;
        params.executor = executor;
        params.activate_all = true;
        params.update_rate = update_rate;
        auto resource_manager =
            std::make_unique<hardware_interface::ResourceManager>(params, true /*load*/);

        // D5: bring-up is part of starting, not of the first control cycle. A component left
        // short of ACTIVE means the hardware never came up — name it and exit for the supervisor.
        bool bringup_ok = true;
        for (const auto& component : resource_manager->get_components_status()) {
            if (component.second.state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
                RCLCPP_FATAL(logger,
                    "hardware component '%s' did not reach ACTIVE (state id %d) — exiting 1 so "
                    "the supervisor retries", component.first.c_str(),
                    static_cast<int>(component.second.state.id()));
                bringup_ok = false;
            }
        }
        if (!bringup_ok) {
            rclcpp::shutdown();
            return 1;
        }

        // The manager's cycle rate is its own, not the resource manager's: measured, a manager
        // built with ResourceManagerParams{update_rate = 50} still reports get_update_rate() ==
        // 100 (the node's default), so the rate has to be handed to the manager node too.
        // 4.50.0 has no ControllerManagerOptions — the 5th parameter of both constructors is
        // rclcpp::NodeOptions (installed controller_manager.hpp:60-72).
        rclcpp::NodeOptions cm_options;
        cm_options.parameter_overrides({
            rclcpp::Parameter("use_sim_time", false),
            rclcpp::Parameter("update_rate", static_cast<int>(update_rate)),
        });

        controller_manager::ControllerManager controller_manager(
            std::move(resource_manager), executor, "controller_manager", "", cm_options);

        // Services and the component's own endpoints need the executor to run while the control
        // loop holds this thread; without this the manager answers nothing and a spawner would
        // block forever.
        std::thread spinner([&executor]() { executor->spin(); });

        // WallRate, not Rate: the cycle is wall-clock even when the manager's clock is a
        // simulated one, which is the separation `get_trigger_clock()` documents (ROS clock when
        // use_sim_time is set, the steady clock otherwise).
        rclcpp::WallRate cycle(controller_manager.get_update_rate());
        const rclcpp::Duration period = rclcpp::Duration::from_seconds(
            1.0 / static_cast<double>(controller_manager.get_update_rate()));
        RCLCPP_INFO(logger, "control loop at %u Hz", controller_manager.get_update_rate());
        while (rclcpp::ok()) {
            const rclcpp::Time now = controller_manager.get_trigger_clock()->now();
            controller_manager.read(now, period);
            controller_manager.update(now, period);
            controller_manager.write(now, period);
            cycle.sleep();
        }

        controller_manager.shutdown_controllers();
        executor->cancel();
        spinner.join();
    } catch (const std::exception& e) {
        // A description that will not parse, a plugin that will not load, a bad parameter: all
        // throw out of the calls above. C11: say which, and exit — do not terminate.
        RCLCPP_FATAL(logger, "odrive_ros_control_node: %s — exiting 1", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
