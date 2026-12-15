#include "usb_device.h"
#include "maestro_device.h"
#include "actuator_calibration.hpp"

#include "cr_hand_interfaces/msg/hand_state.hpp"
#include "cr_hand_interfaces/msg/hand_command.hpp"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

using namespace std::chrono_literals;

class MaestroNode : public rclcpp::Node
{
public:
  MaestroNode(const rclcpp::NodeOptions & options)
  : Node("CR_Servo_Node", options)
  {
    this->LoadParameters();

    if (this->useDevice) {
      this->maestroDevice = MaestroDevice::Open(MaestroDevice::ProductID::Maestro_6ch);
      if (!this->maestroDevice) {
        RCLCPP_ERROR(get_logger(), "Failed to open Pololu Maestro USB device!");
        throw std::runtime_error("Failed to open Pololu Maestro USB device");
      } else {
        RCLCPP_INFO(get_logger(), "Pololu Maestro device opened!");
      }
      this->servoCount = this->maestroDevice->GetServoCount();
      this->pulseMinUs = this->maestroDevice->GetServoMinUs();
      this->pulseMaxUs = this->maestroDevice->GetServoMaxUs();
    } else {
      // No Maestro: commands are only echoed on /hand_state and actuator_states,
      // so the hand model can be tried without the hand.
      RCLCPP_WARN(get_logger(), "use_device is false: running without the Pololu Maestro");
      this->maestroDevice = NULL;
      this->servoCount = MaestroNode::num_servos;
      this->pulseMinUs = MaestroDevice::DefaultServoMinUs;
      this->pulseMaxUs = MaestroDevice::DefaultServoMaxUs;
    }

    // initialize servo data
    this->servoCommand = new double[this->servoCount]();
    std::fill(this->servoCommand, this->servoCommand + this->servoCount, 0.0);
    this->servoState = new double[this->servoCount]();
    std::fill(this->servoState, this->servoState + this->servoCount, 0.0);
    this->WriteCommand();

    // create a reentrant callback group
    auto reentrant_group = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = reentrant_group;

    // hand command subscriber
    this->sub_hand_command =
      this->create_subscription<cr_hand_interfaces::msg::HandCommand>(
      "/hand_command", 10,
      [this](const cr_hand_interfaces::msg::HandCommand::SharedPtr msg)
      {
        std::lock_guard<std::mutex> lock(this->rx_);
        this->servoCommand[0] = msg->palm_pos_cmd;
        this->servoCommand[1] = msg->thumb_pos_cmd;
        this->servoCommand[2] = msg->index_pos_cmd;
        this->servoCommand[3] = msg->middle_pos_cmd;
        this->servoCommand[4] = msg->ring_pos_cmd;
        this->servoCommand[5] = msg->little_pos_cmd;
      }, sub_options);

    // hand state publisher
    this->pub_hand_state = this->create_publisher<cr_hand_interfaces::msg::HandState>(
      "/hand_state",
      10);

    // actuator stroke publisher (read by cr_hand_coupling of CRHand_URDF_description)
    this->pub_actuator_states = this->create_publisher<sensor_msgs::msg::JointState>(
      "actuator_states",
      10);
    this->exec_state_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(this->time_pub_state_),
      [this]()
      {
        this->pubState();
        this->WriteCommand();
      });
  }

  ~MaestroNode()
  {
    // explicitly destroy ros objects
    this->sub_hand_command.reset();
    this->exec_state_timer_.reset();
    this->pub_hand_state.reset();
    this->pub_actuator_states.reset();

    delete[] this->servoCommand;
    delete[] this->servoState;

    // destroy the maestro device handle
    if (this->maestroDevice != NULL) {
      delete this->maestroDevice;
      this->maestroDevice = NULL;
    }
  }

private:
  constexpr static int num_servos = 6;
  int time_pub_state_ = 20;
  rclcpp::TimerBase::SharedPtr exec_state_timer_;
  rclcpp::Publisher<cr_hand_interfaces::msg::HandState>::SharedPtr pub_hand_state;
  rclcpp::Subscription<cr_hand_interfaces::msg::HandCommand>::SharedPtr sub_hand_command;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_actuator_states;

  // settings (see config/cr_hand_servo.yaml)
  bool useDevice = true;
  std::vector<std::string> actuatorNames;
  std::vector<double> pulseAtZeroStrokeUs;
  std::vector<double> pulseAtMaxStrokeUs;
  double strokeMaxM = 0.020;

  MaestroDevice * maestroDevice;
  int servoCount;
  double pulseMinUs;
  double pulseMaxUs;
  double * servoCommand;
  double * servoState;
  std::mutex rx_;
  std::mutex tx_;

  // Parameters may already be declared from a parameter file
  // (automatically_declare_parameters_from_overrides), so declare only missing ones.
  template<typename T>
  T Param(const std::string & name, const T & default_value)
  {
    if (!this->has_parameter(name)) {
      this->declare_parameter<T>(name, default_value);
    }
    return this->get_parameter(name).get_value<T>();
  }

  void LoadParameters()
  {
    this->useDevice = this->Param<bool>("use_device", true);
    // channel 0 - 5 = palm, thumb, index, middle, ring, little of HandCommand
    this->actuatorNames = this->Param<std::vector<std::string>>(
      "actuator_names",
      {"thumb_cm", "thumb_mcp", "index", "middle", "ring", "little"});
    this->pulseAtZeroStrokeUs = this->Param<std::vector<double>>(
      "pulse_at_zero_stroke_us", std::vector<double>(MaestroNode::num_servos, 1000.0));
    this->pulseAtMaxStrokeUs = this->Param<std::vector<double>>(
      "pulse_at_max_stroke_us", std::vector<double>(MaestroNode::num_servos, 2000.0));
    this->strokeMaxM = this->Param<double>("stroke_max_m", 0.020);

    const size_t n = MaestroNode::num_servos;
    if (this->actuatorNames.size() != n || this->pulseAtZeroStrokeUs.size() != n ||
      this->pulseAtMaxStrokeUs.size() != n)
    {
      throw std::runtime_error(
              "actuator_names, pulse_at_zero_stroke_us and pulse_at_max_stroke_us "
              "need one entry per channel (6)");
    }
  }

  void pubState()
  {
    auto msg_HandState = cr_hand_interfaces::msg::HandState();
    msg_HandState.palm = sensor_msgs::msg::JointState();
    msg_HandState.thumb = sensor_msgs::msg::JointState();
    msg_HandState.index = sensor_msgs::msg::JointState();
    msg_HandState.middle = sensor_msgs::msg::JointState();
    msg_HandState.ring = sensor_msgs::msg::JointState();
    msg_HandState.little = sensor_msgs::msg::JointState();

    {
      std::lock_guard<std::mutex> lock(this->tx_);
      msg_HandState.palm.name.push_back("palm");
      msg_HandState.palm.position.push_back(this->servoState[0]);

      msg_HandState.thumb.name.push_back("thumb");
      msg_HandState.thumb.position.push_back(this->servoState[1]);

      msg_HandState.index.name.push_back("index");
      msg_HandState.index.position.push_back(this->servoState[2]);

      msg_HandState.middle.name.push_back("middle");
      msg_HandState.middle.position.push_back(this->servoState[3]);

      msg_HandState.ring.name.push_back("ring");
      msg_HandState.ring.position.push_back(this->servoState[4]);

      msg_HandState.little.name.push_back("little");
      msg_HandState.little.position.push_back(this->servoState[5]);
    }

    this->pub_hand_state->publish(msg_HandState);

    // the same commands as actuator strokes in m
    auto msg_ActuatorStates = sensor_msgs::msg::JointState();
    msg_ActuatorStates.header.stamp = this->now();
    {
      std::lock_guard<std::mutex> lock(this->tx_);
      for (auto i = 0; i < MaestroNode::num_servos; i++) {
        const double pulse = cr_hand::CommandToPulseUs(
          this->servoState[i], this->pulseMinUs, this->pulseMaxUs);
        msg_ActuatorStates.name.push_back(this->actuatorNames[i]);
        msg_ActuatorStates.position.push_back(
          cr_hand::PulseToStroke(
            pulse, this->pulseAtZeroStrokeUs[i], this->pulseAtMaxStrokeUs[i],
            this->strokeMaxM));
      }
    }
    this->pub_actuator_states->publish(msg_ActuatorStates);
  }

  void WriteCommand()
  {
    std::scoped_lock lock(this->rx_, this->tx_);
    for (auto i = 0; i < this->servoCount; i++) {
      if (this->maestroDevice != NULL) {
        this->maestroDevice->SetPosition(
          i,
          this->maestroDevice->ConvertToPWMPosition(this->servoCommand[i]));
      }
      this->servoState[i] = this->servoCommand[i];
    }
  }
};

int main(int argc, char * argv[])
{
  try {
    // Initialize ROS
    rclcpp::init(argc, argv);

    // create the node
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<MaestroNode>(node_options);
    RCLCPP_INFO(node->get_logger(), "Application Started!");

    // create multi-threaded executor
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok()) {
      executor.spin_once();
    }

    // Shutdown ROS
    RCLCPP_INFO(node->get_logger(), "Application Stopped!");
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    std::cout << "__ERROR: " << e.what();
  } catch (...) {
    std::cout << "__ERROR: Unknown Exception!";
  }

  return 0;
}
