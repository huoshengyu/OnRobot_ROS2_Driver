#ifndef RG_HW_INTERFACE_HPP
#define RG_HW_INTERFACE_HPP

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "RG.hpp"

namespace rg_hardware_interface
{

    class RGHardwareInterface : public hardware_interface::SystemInterface
    {
    public:
        RGHardwareInterface();
        ~RGHardwareInterface() override;

        // Lifecycle methods
        hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;
        hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
        hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &previous_state) override;
        hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
        hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
        hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &previous_state) override;
        hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &previous_state) override;

        // Export hardware interfaces: position/velocity states and position command for "finger_width"
        std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
        std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

        // Read and write methods
        hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;
        hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

    private:
        void startWorker();
        void stopWorker();
        void workerLoop();

        // The gripper instance (owned by the Modbus worker thread while active).
        std::unique_ptr<RG> gripper_;
        std::string prefix_;

        // Internal joint variables in SI units (metres, metres/sec).
        double finger_width_state_;    // measured state (m)
        double finger_width_velocity_; // finite-difference state velocity (m/s)
        double finger_width_command_;  // commanded position (m)

        // Connection parameters from hardware_info.
        std::string onrobot_type_;
        std::string connection_type_;
        std::string ip_address_;
        int port_;
        std::string device_;

        // Background Modbus worker synchronization.
        std::thread worker_thread_;
        std::mutex state_mutex_;
        std::condition_variable worker_cv_;
        bool worker_running_;
        bool io_ok_;
        size_t consecutive_errors_;
        static constexpr size_t kMaxConsecutiveErrors = 10;
        bool command_pending_;
        bool has_queued_command_;
        double queued_command_;
        double last_sent_command_;
        double latest_width_;
        std::string last_error_msg_;

        rclcpp::Clock::SharedPtr steady_clock_;
    };

} // namespace rg_hardware_interface

#endif // RG_HW_INTERFACE_HPP
