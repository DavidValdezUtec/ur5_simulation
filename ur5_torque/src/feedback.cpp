#include <rclcpp/rclcpp.hpp>


#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <omni_msgs/msg/omni_feedback.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>


#include <iostream>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include <Eigen/Dense>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

using namespace std;

// El frame de referencia se mantiene en "wrist_3_link" (ultimo eslabon del
// robot, antes de la herramienta): ahi es donde va montado el sensor de
// F/T real, independientemente de la herramienta que traiga el xacro de
// cada robot.
void initializeUR5(std::unique_ptr<pinocchio::Model>& model,  std::unique_ptr<pinocchio::Data>& data, pinocchio::FrameIndex& tool_frame_id, const std::string& urdf_xml, const std::string& sensor_frame_name) {     model = std::make_unique<pinocchio::Model>();

    auto logger = rclcpp::get_logger("UR5Kinematics");

    try {
        pinocchio::urdf::buildModelFromXML(urdf_xml, *model);
        RCLCPP_INFO(logger, "URDF cargado exitosamente!");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(logger, "Error cargando URDF: %s", e.what());
        throw;
    }

    data = std::make_unique<pinocchio::Data>(*model); // crea un puntero a los datos de pinocchio
    tool_frame_id = model->getFrameId(sensor_frame_name); // Frame del sensor F/T (ultimo eslabon, antes de la herramienta)

    if (tool_frame_id == static_cast<pinocchio::FrameIndex>(model->nframes)) {
        RCLCPP_ERROR(logger, "Error: Marco '%s' no encontrado en el URDF!", sensor_frame_name.c_str());
        throw std::runtime_error("Frame " + sensor_frame_name + " no encontrado");
    }
}

std::string get_file_path(const std::string& package_name, const std::string& relative_path) {
    try {
        std::string package_share_directory = ament_index_cpp::get_package_share_directory(package_name);
        return package_share_directory + "/" + relative_path;
    } catch (const std::exception& e) {
        throw std::runtime_error("No se pudo encontrar el paquete: " + package_name);
    }
}

std::string read_urdf_file(const std::string& urdf_path) {
    std::ifstream file(urdf_path);
    if (!file.is_open()) {
        throw std::runtime_error("No se pudo abrir el archivo URDF: " + urdf_path);
    }
    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

static bool ends_with(const std::string& str, const std::string& suffix) {
    if (suffix.size() > str.size()) return false;
    return std::equal(suffix.rbegin(), suffix.rend(), str.rbegin());
}

class FuerzaFeedback : public rclcpp::Node {
public:
    FuerzaFeedback() : Node("force_feedback_publisher") {
        // Declarar parámetros de namespace y sensor F/T
        namespace_ = this->declare_parameter<std::string>("namespace", "");
        std::string phantom_namespace = this->declare_parameter<std::string>("ph_namespace", "phantom");
        std::string ft_topic_param = this->declare_parameter<std::string>("ft_topic", "");
        force_filter_alpha_ = this->declare_parameter<double>("force_filter_alpha", 0.2);
        force_filter_alpha_ = std::clamp(force_filter_alpha_, 0.0, 1.0);
        force_escala_ = this->declare_parameter<double>("force_escala", 0.0075);
        force_timeout_sec_ = std::max(0.05, this->declare_parameter<double>("force_timeout_sec", 0.5));
        filter_pub_hz_ = this->declare_parameter<double>("filter_pub_hz", 100.0);

        // Declarar parámetros de mapeo de ejes de traslación
        map_pos_ = {static_cast<int>(this->declare_parameter<double>("map_x", 2.0)),
                    static_cast<int>(this->declare_parameter<double>("map_y", 0.0)),
                    static_cast<int>(this->declare_parameter<double>("map_z", 1.0))};
        sign_pos_ = {this->declare_parameter<double>("sign_x", -1.0),
                     this->declare_parameter<double>("sign_y", 1.0),
                     this->declare_parameter<double>("sign_z", 1.0)};

        // Tópico de fuerza/torque: si 'ft_topic' se especifica (ej. sensor
        // externo conectado aparte en un UR5 CB3), tiene prioridad; si no, se
        // usa force_torque_sensor_broadcaster/wrench (UR5e real y Gazebo).
        if (!ft_topic_param.empty()) {
            force_torque_topic_ = ft_topic_param;
        } else {
            force_torque_topic_ = namespace_.empty()
                ? std::string("/force_torque_sensor_broadcaster/wrench")
                : std::string("/" + namespace_ + "/force_torque_sensor_broadcaster/wrench");
        }
        std::string joint_states_topic = namespace_.empty() ? std::string("/joint_states") : std::string("/"+namespace_+"/joint_states");
        // El URDF puede llegar ya resuelto (post-xacro) vía el parámetro
        // estándar 'robot_description', o via 'urdf_path' (archivo). Si
        // ninguno se especifica, se usa el ur5e.urdf genérico del paquete
        // ur5_description.
        std::string robot_description_param = this->declare_parameter<std::string>("robot_description", "");
        std::string urdf_path_param = this->declare_parameter<std::string>("urdf_path", "");
        std::string urdf_xml;
        std::string sensor_frame_name;
        if (!robot_description_param.empty()) {
            urdf_xml = robot_description_param;
            // El URDF dinámico (post-xacro) prefija todos los links por robot
            // (tf_prefix = "<namespace>_"), incluido 'wrist_3_link'.
            const std::string tf_prefix = namespace_.empty() ? std::string("") : (namespace_ + "_");
            sensor_frame_name = tf_prefix + "wrist_3_link";
        } else {
            std::string urdf_path = urdf_path_param.empty()
                ? get_file_path("ur5_description", "urdf/ur5e.urdf")
                : urdf_path_param;
            urdf_xml = read_urdf_file(urdf_path);
            // URDF legado: genérico, sin tf_prefix.
            sensor_frame_name = "wrist_3_link";
        }

        initializeUR5(model, data, tool_frame_id, urdf_xml, sensor_frame_name);
        RCLCPP_INFO(this->get_logger(),
            "Feedback háptico inicializado: sensor='%s', frame='%s', salida='/%s/force_feedback', force_escala=%.5f",
            force_torque_topic_.c_str(), sensor_frame_name.c_str(), phantom_namespace.c_str(), force_escala_);

        param_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&FuerzaFeedback::on_parameters_set, this, std::placeholders::_1));

        std::string filter_state_topic = namespace_.empty()
            ? std::string("/force_feedback_publisher/filter_state")
            : std::string("/" + namespace_ + "/force_feedback_publisher/filter_state");
        force_feedback_pub_ = this->create_publisher<omni_msgs::msg::OmniFeedback>("/"+phantom_namespace+"/force_feedback", 10);
        filter_state_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(filter_state_topic, 10);
        ur5e_force_sub_ = this->create_subscription<geometry_msgs::msg::WrenchStamped>(force_torque_topic_, 10,
            std::bind(&FuerzaFeedback::ur5e_force_callback, this, std::placeholders::_1)); 
        joint_states_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(joint_states_topic, 10, std::bind(&FuerzaFeedback::update_joint_positions, this, std::placeholders::_1));
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), std::bind(&FuerzaFeedback::publish_force_feedback, this));
    }
private:
    rcl_interfaces::msg::SetParametersResult on_parameters_set(
        const std::vector<rclcpp::Parameter>& params)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "";

        double new_escala = force_escala_;
        double new_alpha = force_filter_alpha_;
        Eigen::Vector3i new_map = map_pos_;
        Eigen::Vector3d new_sign = sign_pos_;

        for (const auto& p : params) {
            const auto& name = p.get_name();
            if (name == "force_escala") {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
                    result.successful = false;
                    result.reason = "force_escala debe ser double";
                    return result;
                }
                const double v = p.as_double();
                if (!std::isfinite(v) || v < 0.0) {
                    result.successful = false;
                    result.reason = "force_escala debe ser finito y >= 0.0";
                    return result;
                }
                new_escala = v;
            } else if (name == "force_filter_alpha") {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
                    result.successful = false;
                    result.reason = "force_filter_alpha debe ser double";
                    return result;
                }
                const double v = p.as_double();
                if (!std::isfinite(v) || v < 0.0 || v > 1.0) {
                    result.successful = false;
                    result.reason = "force_filter_alpha debe estar en [0.0, 1.0]";
                    return result;
                }
                new_alpha = v;
            } else if (name == "map_x" || name == "map_y" || name == "map_z") {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
                    result.successful = false;
                    result.reason = name + " debe ser double (0.0, 1.0 o 2.0)";
                    return result;
                }
                const int idx = static_cast<int>(std::lround(p.as_double()));
                if (idx < 0 || idx > 2) {
                    result.successful = false;
                    result.reason = name + " debe estar en [0, 2]";
                    return result;
                }
                if (name == "map_x") new_map.x() = idx;
                else if (name == "map_y") new_map.y() = idx;
                else new_map.z() = idx;
            } else if (name == "sign_x" || name == "sign_y" || name == "sign_z") {
                if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
                    result.successful = false;
                    result.reason = name + " debe ser double (+1.0 o -1.0)";
                    return result;
                }
                const double s = p.as_double();
                if (!(s == 1.0 || s == -1.0)) {
                    result.successful = false;
                    result.reason = name + " debe ser 1.0 o -1.0";
                    return result;
                }
                if (name == "sign_x") new_sign.x() = s;
                else if (name == "sign_y") new_sign.y() = s;
                else new_sign.z() = s;
            }
        }

        force_escala_ = new_escala;
        force_filter_alpha_ = new_alpha;
        map_pos_ = new_map;
        sign_pos_ = new_sign;
        RCLCPP_INFO(this->get_logger(),
            "Parámetros de feedback actualizados: force_escala=%.5f, alpha=%.2f",
            force_escala_, force_filter_alpha_);
        return result;
    }

    void publish_zero_force() {
        auto zero_msg = omni_msgs::msg::OmniFeedback();
        zero_msg.force.x = 0.0;
        zero_msg.force.y = 0.0;
        zero_msg.force.z = 0.0;
        zero_msg.position.x = 0.0;
        zero_msg.position.y = 0.0;
        zero_msg.position.z = 0.0;
        force_feedback_pub_->publish(zero_msg);
    }

    void ur5e_force_callback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
        const auto & raw_force = msg->wrench.force;
        const auto & raw_torque = msg->wrench.torque;

        // Descartar NaN / Inf (p. ej. mock_components en fake_hardware o
        // sensor aún no inicializado): std::min(3.3, NaN) devolvería +3.3 N.
        if (!std::isfinite(raw_force.x) || !std::isfinite(raw_force.y) || !std::isfinite(raw_force.z)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Lectura de fuerza no finita (NaN/Inf) en '%s'; se descarta.",
                force_torque_topic_.c_str());
            return;
        }

        const auto now = std::chrono::steady_clock::now();
        if (has_valid_force_) {
            const double dt = std::chrono::duration<double>(now - last_force_rx_time_).count();
            if (dt > 1e-5 && dt < 0.5) {
                const double inst_hz = 1.0 / dt;
                measured_fs_hz_ = (measured_fs_hz_ <= 0.0)
                    ? inst_hz
                    : (0.05 * inst_hz + 0.95 * measured_fs_hz_);
            }
        }
        last_force_rx_time_ = now;
        has_valid_force_ = true;

        const double tx = std::isfinite(raw_torque.x) ? raw_torque.x : 0.0;
        const double ty = std::isfinite(raw_torque.y) ? raw_torque.y : 0.0;
        const double tz = std::isfinite(raw_torque.z) ? raw_torque.z : 0.0;

        // Filtro pasa-bajos de 1er orden: y = a*x + (1-a)*y_prev
        if (!force_filter_initialized_ || force_filter_alpha_ >= 1.0) {
            last_ur5e_force_ = raw_force;
            last_ur5e_torque_.x = tx;
            last_ur5e_torque_.y = ty;
            last_ur5e_torque_.z = tz;
            force_filter_initialized_ = true;
        } else {
            const double a = force_filter_alpha_;
            last_ur5e_force_.x = a * raw_force.x + (1.0 - a) * last_ur5e_force_.x;
            last_ur5e_force_.y = a * raw_force.y + (1.0 - a) * last_ur5e_force_.y;
            last_ur5e_force_.z = a * raw_force.z + (1.0 - a) * last_ur5e_force_.z;
            last_ur5e_torque_.x = a * tx + (1.0 - a) * last_ur5e_torque_.x;
            last_ur5e_torque_.y = a * ty + (1.0 - a) * last_ur5e_torque_.y;
            last_ur5e_torque_.z = a * tz + (1.0 - a) * last_ur5e_torque_.z;
        }

        // Publicación diezmada (100 Hz por defecto) de lectura cruda + filtrada
        // para el panel de calibración del filtro en tiempo real.
        if (filter_pub_hz_ > 0.0) {
            const double since_pub = std::chrono::duration<double>(now - last_filter_pub_time_).count();
            if (!filter_pub_initialized_ || since_pub >= (1.0 / filter_pub_hz_)) {
                last_filter_pub_time_ = now;
                filter_pub_initialized_ = true;
                std_msgs::msg::Float64MultiArray state_msg;
                state_msg.data = {
                    raw_force.x, raw_force.y, raw_force.z,
                    tx, ty, tz,
                    last_ur5e_force_.x, last_ur5e_force_.y, last_ur5e_force_.z,
                    last_ur5e_torque_.x, last_ur5e_torque_.y, last_ur5e_torque_.z,
                    measured_fs_hz_,
                    force_filter_alpha_
                };
                filter_state_pub_->publish(state_msg);
            }
        }
    }

    // Funciones auxiliares para mapeo de joints
    std::vector<std::string> get_expected_joint_names() const {
        std::string prefix = namespace_.empty() ? std::string("") : (namespace_ + std::string("_"));
        return {
            prefix + "shoulder_pan_joint",
            prefix + "shoulder_lift_joint",
            prefix + "elbow_joint",
            prefix + "wrist_1_joint",
            prefix + "wrist_2_joint",
            prefix + "wrist_3_joint"
        };
    }

    std::vector<std::string> get_expected_base_joint_names() const {
        return {
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint"
        };
    }

    bool same_name_list(const std::vector<std::string>& a, const std::vector<std::string>& b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i)
            if (a[i] != b[i]) return false;
        return true;
    }

    void rebuild_joint_index_map(const sensor_msgs::msg::JointState::SharedPtr& msg) {
        joint_map_initialized_ = false;
        joint_index_map_.assign(6, -1);
        last_js_names_ = msg->name;

        const auto expected = get_expected_joint_names();
        const auto expected_base = get_expected_base_joint_names();

        // Mapa rápido de nombre -> índice del mensaje
        std::unordered_map<std::string, int> name_to_idx;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            name_to_idx[msg->name[i]] = static_cast<int>(i);
        }

        // 1) Intento por coincidencia exacta
        int found_exact = 0;
        for (int i = 0; i < 6; ++i) {
            auto it = name_to_idx.find(expected[i]);
            if (it != name_to_idx.end()) {
                joint_index_map_[i] = it->second;
                found_exact++;
            }
        }

        // 2) Fallback: buscar por nombre base exacto si faltan
        if (found_exact < 6) {
            for (int i = 0; i < 6; ++i) {
                if (joint_index_map_[i] == -1) {
                    auto it = name_to_idx.find(expected_base[i]);
                    if (it != name_to_idx.end()) {
                        joint_index_map_[i] = it->second;
                        found_exact++;
                    }
                }
            }
        }

        // 3) Último recurso: buscar entradas que terminen con el nombre base
        if (found_exact < 6) {
            for (int i = 0; i < 6; ++i) {
                if (joint_index_map_[i] == -1) {
                    for (const auto& [name, idx] : name_to_idx) {
                        if (ends_with(name, expected_base[i])) {
                            joint_index_map_[i] = idx;
                            found_exact++;
                            break;
                        }
                    }
                }
            }
        }

        if (found_exact == 6) {
            joint_map_initialized_ = true;
            RCLCPP_INFO(this->get_logger(), "Mapa de joints construido exitosamente!");
        } else {
            RCLCPP_ERROR(this->get_logger(), "No se pudieron mapear todos los joints. Solo %d de 6", found_exact);
        }
    }

    void update_joint_positions(const sensor_msgs::msg::JointState::SharedPtr msg) {
        last_joint_state_ = msg;
        
        // (Re)construir mapeo si es la primera vez o si la lista de nombres cambió
        if (!joint_map_initialized_ || !same_name_list(msg->name, last_js_names_)) {
            rebuild_joint_index_map(msg);
        }

        if (!joint_map_initialized_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Mapa de joints no inicializado. Esperando mensajes válidos...");
            return;
        }

        // Reordenar posiciones y velocidades según el mapeo
        for (int i = 0; i < 6; ++i) {
            int idx = joint_index_map_[i];
            if (idx >= 0 && idx < static_cast<int>(msg->position.size())) {
                q_[i] = msg->position[idx];
            }
            if (idx >= 0 && idx < static_cast<int>(msg->velocity.size())) {
                qd_[i] = msg->velocity[idx];
            } else {
                qd_[i] = 0.0; // Por seguridad
            }
        }

        // Imprimir las posiciones articulares (opcional)
        //RCLCPP_INFO(this->get_logger(), "Posiciones articulares: %.4f %.4f %.4f %.4f %.4f %.4f",
        //    q_[0], q_[1], q_[2], q_[3], q_[4], q_[5]);
        // Imprimir las velocidades articulares (opcional)
        //RCLCPP_INFO(this->get_logger(), "Velocidades articulares: %.4f %.4f %.4f %.4f %.4f %.4f",
        //    qd_[0], qd_[1], qd_[2], qd_[3], qd_[4], qd_[5]);
    }

    void publish_force_feedback() {
        // Si no hay sensor conectado (ej. UR5 real sin sensor externo) o
        // dejó de publicar hace más de force_timeout_sec_, asegurar fuerza 0
        // y no publicar lecturas obsoletas.
        const auto now = std::chrono::steady_clock::now();
        const double age_sec = has_valid_force_
            ? std::chrono::duration<double>(now - last_force_rx_time_).count()
            : 0.0;
        if (!has_valid_force_ || age_sec > force_timeout_sec_) {
            if (feedback_active_) {
                publish_zero_force();
                feedback_active_ = false;
                force_filter_initialized_ = false;
                RCLCPP_WARN(this->get_logger(),
                    "Sin lecturas recientes en '%s' (%.2f s > %.2f s). Fuerza háptica puesta en cero.",
                    force_torque_topic_.c_str(), age_sec, force_timeout_sec_);
            } else {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "Esperando datos de sensor F/T en '%s' (publicadores: %zu)...",
                    force_torque_topic_.c_str(), ur5e_force_sub_->get_publisher_count());
            }
            return;
        }

        if (!joint_map_initialized_) {
            return;
        }

        auto message = omni_msgs::msg::OmniFeedback();
        message.force.x = last_ur5e_force_.x;
        message.force.y = last_ur5e_force_.y;
        message.force.z = last_ur5e_force_.z;

        //actualizar la cinemática directa
        pinocchio::forwardKinematics(*model, *data, q_, qd_);
        pinocchio::updateFramePlacements(*model, *data);

        //obtiene la orientación del efector final (marco del sensor F/T)
        R = data->oMf[tool_frame_id].rotation();

        //obtiene las fuerzas rotadas al sistema de coordenadas global
        Eigen::Vector3d fuerza_efector(message.force.x, message.force.y, message.force.z);
        Eigen::Vector3d fuerza_base = R * fuerza_efector;

        double escala = force_escala_;
        // Posición (opcional)
        message.position.x = 0.0;
        message.position.y = 0.0;
        message.position.z = 0.0;
        
        // Array con las componentes de fuerza base para mapeo dinámico
        Eigen::Vector3d fuerza_array = fuerza_base;
        std::array<double, 3> fuerza_components = {fuerza_array.x(), fuerza_array.y(), fuerza_array.z()};
        
        // Aplicar mapeo de ejes y signos dinamicamente
        std::array<double, 3> fuerza_mapeada;
        for (int i = 0; i < 3; ++i) {
            int src_idx = map_pos_[i];
            if (src_idx >= 0 && src_idx < 3 && std::isfinite(fuerza_components[src_idx])) {
                fuerza_mapeada[i] = sign_pos_[i] * fuerza_components[src_idx] * escala;
            } else {
                fuerza_mapeada[i] = 0.0;
            }
        }
        
        // Saturar la fuerza a ±3.3 N por componente
        message.force.x = std::clamp(fuerza_mapeada[0], -3.3, 3.3);
        message.force.y = std::clamp(fuerza_mapeada[1], -3.3, 3.3);
        message.force.z = std::clamp(fuerza_mapeada[2], -3.3, 3.3);
        force_feedback_pub_->publish(message);
        feedback_active_ = true;
        RCLCPP_DEBUG(this->get_logger(),
            "OmniFeedback publicado: Fuerza [%.2f, %.2f, %.2f]",
            message.force.x, message.force.y, message.force.z);
    }


    Eigen::VectorXd q_ = Eigen::VectorXd::Zero(6);
    Eigen::VectorXd qd_ = Eigen::VectorXd::Zero(6);
    //orientacion del efector final
    Eigen::Matrix3d R;

    // Variables para mapeo dinámico de joints
    std::vector<int> joint_index_map_{};
    bool joint_map_initialized_ = false;
    std::vector<std::string> last_js_names_{};
    std::string namespace_;
    std::string force_torque_topic_;
    
    // Variables para mapeo de ejes de traslación y rotación
    Eigen::Vector3i map_pos_;  // Mapeo: x<-map_pos_[0], y<-map_pos_[1], z<-map_pos_[2]
    Eigen::Vector3d sign_pos_; // Signos: sx, sy, sz
    double force_filter_alpha_ = 0.2;
    double force_timeout_sec_ = 0.5;
    bool force_filter_initialized_ = false;
    bool has_valid_force_ = false;
    bool feedback_active_ = false;
    double force_escala_ = 0.0075;
    double filter_pub_hz_ = 100.0;
    double measured_fs_hz_ = 0.0;
    bool filter_pub_initialized_ = false;
    std::chrono::steady_clock::time_point last_force_rx_time_{};
    std::chrono::steady_clock::time_point last_filter_pub_time_{};


    rclcpp::Publisher<omni_msgs::msg::OmniFeedback>::SharedPtr force_feedback_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr filter_state_pub_;
    rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr ur5e_force_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    geometry_msgs::msg::Vector3 last_ur5e_force_;
    geometry_msgs::msg::Vector3 last_ur5e_torque_;
    std::unique_ptr<pinocchio::Model> model; // declarar puntero único para el modelo
    std::unique_ptr<pinocchio::Data> data; // declarar puntero único para los datos  
    pinocchio::FrameIndex tool_frame_id; 
    sensor_msgs::msg::JointState::SharedPtr last_joint_state_;    
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;



};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FuerzaFeedback>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}