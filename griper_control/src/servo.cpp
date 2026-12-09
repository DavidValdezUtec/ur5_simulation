#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include "omni_msgs/msg/omni_button_event.hpp"
#include "std_msgs/msg/float32.hpp"

class ButtonToServoNode : public rclcpp::Node
{
public:
  ButtonToServoNode()
  : Node("button_to_servo_node")
  {
    // Parámetros configurables
    servo_id_ = this->declare_parameter<int>("servo", 1);
    open_angle_ = this->declare_parameter<double>("open_angle", 0.0);
    closed_angle_ = this->declare_parameter<double>("closed_angle", 90.0);
    std::string button_topic = this->declare_parameter<std::string>(
      "button_topic", "/phantom1/button");
    std::string servo_topic_param = this->declare_parameter<std::string>(
      "servo_topic", "");
    trigger_button_ = this->declare_parameter<std::string>("trigger_button", "grey");
    toggle_mode_ = this->declare_parameter<bool>("toggle_mode", true);
    skip_first_grey_press_ = this->declare_parameter<bool>("skip_first_grey_press", false);
    double republish_hz = this->declare_parameter<double>("republish_hz", 5.0);

    if (!servo_topic_param.empty()) {
      servo_topic_ = (servo_topic_param.front() == '/')
        ? servo_topic_param
        : ("/" + servo_topic_param);
    } else {
      servo_topic_ = "/servo" + std::to_string(servo_id_) + "/servo_cmd";
    }
    if (!button_topic.empty() && button_topic.front() != '/') {
      button_topic = "/" + button_topic;
    }

    current_angle_ = static_cast<float>(open_angle_);

    RCLCPP_INFO(this->get_logger(), "Configuración del servo gripper (ESP32 micro-ROS):");
    RCLCPP_INFO(this->get_logger(), "  - Ángulo abierto: %.1f deg", open_angle_);
    RCLCPP_INFO(this->get_logger(), "  - Ángulo cerrado: %.1f deg", closed_angle_);
    RCLCPP_INFO(this->get_logger(), "  - Botón activo: %s (%s)",
      trigger_button_.c_str(), toggle_mode_ ? "alternar al presionar" : "mantener presionado");
    RCLCPP_INFO(this->get_logger(), "  - Escuchando botones en: %s", button_topic.c_str());
    RCLCPP_INFO(this->get_logger(), "  - Publicando ángulo (Float32) en: %s", servo_topic_.c_str());

    servo_pub_ = this->create_publisher<std_msgs::msg::Float32>(servo_topic_, 10);

    button_sub_ = this->create_subscription<omni_msgs::msg::OmniButtonEvent>(
      button_topic,
      10,
      std::bind(&ButtonToServoNode::buttonCallback, this, std::placeholders::_1));

    // Reenvío periódico opcional (5 Hz por defecto, igual que el nodo Python)
    // para sincronizar el ESP32 si se conecta o reinicia después de arrancar.
    if (republish_hz > 0.0) {
      auto period = std::chrono::duration<double>(1.0 / republish_hz);
      timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(period),
        std::bind(&ButtonToServoNode::publishAngle, this));
    }

    publishAngle();
    RCLCPP_INFO(this->get_logger(), "Nodo button_to_servo listo.");
  }

private:
  void publishAngle()
  {
    std_msgs::msg::Float32 msg;
    msg.data = current_angle_;
    servo_pub_->publish(msg);
  }

  void setGripperClosed(bool closed)
  {
    gripper_closed_ = closed;
    current_angle_ = static_cast<float>(gripper_closed_ ? closed_angle_ : open_angle_);
    RCLCPP_INFO(
      this->get_logger(), "%s pinza -> ángulo: %.1f deg",
      gripper_closed_ ? "Cerrando" : "Abriendo",
      current_angle_);
    publishAngle();
  }

  void buttonCallback(const omni_msgs::msg::OmniButtonEvent::SharedPtr msg)
  {
    const bool use_white = (trigger_button_ == "white");
    const bool active_pressed = use_white ? (msg->white_button == 1) : (msg->grey_button == 1);
    const bool prev_active = use_white ? previous_white_button_state_ : previous_grey_button_state_;

    // Cuando se lanza junto a controller_node, el primer pulso del botón gris
    // captura la pose inicial para iniciar la teleoperación; omitirlo evita
    // que la pinza se cierre accidentalmente al habilitar el seguimiento.
    if (!use_white && skip_first_grey_press_ && active_pressed && !prev_active) {
      skip_first_grey_press_ = false;
      previous_grey_button_state_ = (msg->grey_button == 1);
      previous_white_button_state_ = (msg->white_button == 1);
      RCLCPP_INFO(
        this->get_logger(),
        "Primer pulso del botón gris omitido (activación de teleoperación); "
        "los siguientes accionarán la pinza.");
      return;
    }

    if (toggle_mode_) {
      // Flanco ascendente: alterna entre abierto (0°) y cerrado (90°)
      if (active_pressed && !prev_active) {
        setGripperClosed(!gripper_closed_);
      }
    } else {
      // Modo mantener: cierra al presionar, abre al soltar
      if (active_pressed != prev_active) {
        setGripperClosed(active_pressed);
      }
    }

    previous_grey_button_state_ = (msg->grey_button == 1);
    previous_white_button_state_ = (msg->white_button == 1);
  }

  rclcpp::Subscription<omni_msgs::msg::OmniButtonEvent>::SharedPtr button_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr servo_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  int servo_id_ = 1;
  double open_angle_ = 0.0;
  double closed_angle_ = 90.0;
  std::string servo_topic_;
  std::string trigger_button_ = "grey";
  bool toggle_mode_ = true;
  bool skip_first_grey_press_ = false;

  bool gripper_closed_ = false;
  float current_angle_ = 0.0f;

  bool previous_grey_button_state_ = false;
  bool previous_white_button_state_ = false;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ButtonToServoNode>());
  rclcpp::shutdown();
  return 0;
}
