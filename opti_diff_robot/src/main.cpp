#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "opti_diff_robot/dynamics.hpp"
#include "opti_diff_robot/cbf_clf.hpp"
#include "opti_diff_robot/qp_formulation.hpp"

#include <cmath>
#include <vector>
#include <Eigen/Dense>
#include <fstream>


inline double wrapToPi(double angle)
{
    return std::atan2(
        std::sin(angle),
        std::cos(angle)
    );
}

class CbfClfNode : public rclcpp::Node
{
public:

    CbfClfNode()
    : Node("cbf_clf_node")
    {
        file_.open("Resultados_Experimento.txt", std::ios::out);

        if (!file_.is_open())
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "No se pudo abrir el archivo");
            return;
        }

        file_ << "t x y theta v w D h l2 cbf clf cbf_con clf_con delta tau1 tau2"<< std::endl;

        odometry_measurement_.setZero();
        odometry_received_ = false;

        // ================================================
        // Suscriptor de odometría
        // ================================================
        pos_sub_ = // Cambiar por /Odometria_sf
            this->create_subscription<std_msgs::msg::Float64MultiArray>(
                "/Odometria_kf",
                10,
                std::bind(
                    &CbfClfNode::odometryCallback,
                    this,
                    std::placeholders::_1
                )
            );

        // ================================================
        // Parámetros del modelo
        // ================================================
        model_init(&robot_);

        robot_.mass     = 4;
        robot_.distance = 0;
        robot_.gamma    = 0; //Ajustar este dato -4 podría ser una buena opción
        robot_.inertia  = 0.1e-4;
        robot_.r        = 0.35;
        robot_.R        = 0.1;
        robot_.Ts       = 0.015;

        // ================================================
        // Ganancias — idénticas al MATLAB
        // ================================================
         robot_.kx     = 20;
        robot_.ky     = 8;
        robot_.ktheta = 8;
        robot_.kv     = 2;
        robot_.kw     = 12;
        /*
        robot_.kx     = 12;
        robot_.ky     = 8;
        robot_.ktheta = 6.5;
        robot_.kv     = 2;
        robot_.kw     = 5;*/

        // ================================================
        // Estado inicial
        // ================================================
        robot_.q     << 0.0, 0.0, 0.0;
        

        robot_.etha  <<  0.0, 0.0;
        
        const int    N      = 2200;
        const double x_fin  = 4.5;

        xi_.resize(N);
        yi_.resize(N);

        for (int i = 0; i < N; i++)
        {
            double a = static_cast<double>(i) / (N - 1);
            xi_[i] = x_fin * a + 0.5;
            yi_[i] = 0.0;
        }

        trajectory_index_ = 0;

        // ================================================
        // Publishers
        // ================================================

        // /tau_control — señal de control [tau1, tau2]
        tau_publisher_ =
            this->create_publisher<std_msgs::msg::Float64MultiArray>(
                "/tau_control", 10
            );

        // /robot_state — estado completo para grabación
        // y visualización (equivale a q_real, etha_real)
        state_publisher_ =
            this->create_publisher<std_msgs::msg::Float64MultiArray>(
                "/robot_state", 10
            );

        // /cbf_clf_data — h, l, condiciones (equivale a
        // cbf, clf, cbf_condition, clf_condition de MATLAB)
        cbf_clf_publisher_ =
            this->create_publisher<std_msgs::msg::Float64MultiArray>(
                "/cbf_clf_data", 10
            );

        Ts_real = 0.015; // 20 ms, igual que el timer
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(
                static_cast<int>(Ts_real * 1000.0)
            ),
            std::bind(&CbfClfNode::control_loop, this)
        );

        RCLCPP_INFO(this->get_logger(), "Nodo CBF-CLF iniciado");
    }
    ~CbfClfNode()
    {
        if (file_.is_open())
        {
            file_.close();
        }
    }

private:

    void control_loop()
    {
        
        if (!new_odom_received_)
        {
            return;
        }

        new_odom_received_ = false;

        rclcpp::Time now = this->now();

        if(first_control_)
        {
            first_control_ = false;
            last_control_time_ = now;
        }
        else
        {
            Ts_control_ =
                (now - last_control_time_).seconds();

            last_control_time_ = now;
        }
        
        clock_t start = clock();
        if (trajectory_index_ >= xi_.size() - 1)
        {
            RCLCPP_INFO_ONCE(this->get_logger(),
                "Trayectoria finalizada en indice %zu",
                trajectory_index_
            );
            timer_->cancel();
            return;
        }
        
        
        const size_t i = trajectory_index_;

        // Parametros
        const double tf      = 0.1;
        const double d_safe  = 0.5;
        const double alpha   = 8.0;
        const double phi     = 5.0;
        const double a_obj   = 0.0;
        const double tau_max = 0.04;
        const double tau_max_nom = 0.1;


        // Vector de tiempo
        double t = trajectory_index_*robot_.Ts;

        // ================================================
        // Velocidad deseada de trayectoria
        // MATLAB: q_dot = (1/Ts)*[xi(i+1)-xi(i), ...]
        // ================================================
        Eigen::Vector3d q_dot_traj;
        q_dot_traj << 
            (xi_[i+1] - xi_[i]) / Ts_control_,
            (yi_[i+1] - yi_[i]) / Ts_control_,
            0.0;
        
        double v_obj =std::sqrt(
                q_dot_traj(0) * q_dot_traj(0) +
                q_dot_traj(1) * q_dot_traj(1)
            );

        // Información proveniente del filtro de Kalman
        robot_.q = odometry_measurement_;          
        robot_.etha = velocity_measurement_;

        // ================================================
        // Distancia al waypoint siguiente
        // MATLAB: D = sqrt((xi(i+1)-q(1))^2 + ...)
        // ================================================
        const double D = std::sqrt(
            std::pow(xi_[i+1] - robot_.q(0), 2) +
            std::pow(yi_[i+1] - robot_.q(1), 2)
        );

        // ================================================
        // Matrices dinámicas
        // Orden explícito igual que MATLAB:
        // Mb = Estimate_Mb, Bb = B_estimate, Vm_b = Vm_estimate
        // ================================================
        Estimate_S(&robot_);
        Estimate_M(&robot_);
        Estimate_Mb(&robot_);
        Estimate_B(&robot_);
        Estimate_Bb(&robot_);
        Estimate_Vm_b(&robot_);
        Estimate_F_b(&robot_); // Estimación de fuerzas disipativas

        // ================================================
        // etha_ref desde modelo cinemático
        // ================================================
        robot_.etha_ref =
            robot_.S
                .completeOrthogonalDecomposition()
                .solve(q_dot_traj);
        

        // Error de posición
        double dx = xi_[i+1] - robot_.q(0);
        double dy = yi_[i+1] - robot_.q(1);

        double ex =
            std::cos(robot_.q(2))*dx +
            std::sin(robot_.q(2))*dy;

        double ey =
        -std::sin(robot_.q(2))*dx +
            std::cos(robot_.q(2))*dy;

        double dx_ref =
            xi_[i+1]-xi_[i];

        double dy_ref =
            yi_[i+1]-yi_[i];

        double theta_d = atan2(dy_ref, dx_ref);        
        double e_theta = wrapToPi(theta_d - robot_.q(2));

        Eigen::Vector3d error_pos;
        error_pos << ex, ey, e_theta;             

        // Ley de control cinemático
        // MATLAB:
        // etha_ref(1) = etha_ref(1)*cos(ep(3))
        //             - etha_ref(2)*d*cos(g)*sin(ep(3))
        //             + kx*ep(1)
        // etha_ref(2) = etha_ref(2)
        //             + etha_ref(1)*(ky*ep(2)+ktheta*sin(ep(3)))
    
        Eigen::Vector2d etha_ref_ctrl;
        //Eigen::Vector2d etha_ref_ctrl_prev;
        etha_ref_ctrl << 
            robot_.etha_ref(0) * std::cos(error_pos(2))
            - robot_.etha_ref(1) * robot_.distance
              * std::cos(robot_.gamma) * std::sin(error_pos(2))
            + robot_.kx * error_pos(0),

            robot_.etha_ref(1)
            + robot_.etha_ref(0) * (
                robot_.ky * error_pos(1)
                + robot_.ktheta * std::sin(error_pos(2))
            );


        Eigen::Vector2d etha_ref_dot;

        if(trajectory_index_==0)
        {
            etha_ref_dot.setZero();
        }
        else
        {
            etha_ref_dot =
                (etha_ref_ctrl-etha_ref_ctrl_prev)/Ts_control_;
        }         
        
        Eigen::Vector2d error_etha = etha_ref_ctrl - robot_.etha;
        
        robot_.etha_dot << 
            robot_.kv * error_etha(0) + etha_ref_dot(0),
            robot_.kw * error_etha(1) + etha_ref_dot(1);

        etha_ref_ctrl_prev = etha_ref_ctrl;
        // ================================================
        // Torque nominal
        // MATLAB: tau_nom = pinv(Bb)*(Mb*etha_dot + Vm_b*etha)
        // ================================================
    
        Eigen::Vector2d tau_nom =
            robot_.B_b.completeOrthogonalDecomposition().solve(
                robot_.Mb * robot_.etha_dot
                + robot_.Vm_b * robot_.etha
                + robot_.F_b * robot_.etha 
            );
        
        // ================================================
        // CBF y CLF
        // ================================================
        double v_robot = robot_.etha(0);
        auto cbf = ComputeCBF(&robot_, D, tf, v_obj, d_safe, alpha, v_robot);
        auto clf = ComputeCLF(&robot_, v_obj, phi, a_obj, v_robot);

        const double h = D - d_safe - tf * robot_.etha(0);
        const double l = robot_.etha(0) - v_obj;

        // PROCESO DE OPTIMIZACIÓN
        auto sol = qp_cbf_clf(tau_nom, &clf, &cbf, tau_max, h);
    

        robot_.tau << sol.tau1, sol.tau2;

        Eigen::RowVector2d e1;
        e1 << 1.0, 0.0;

        auto Mb_solver = robot_.Mb.ldlt();

        double dot_v =
        (
        e1 *
        Mb_solver.solve(
        robot_.B_b*robot_.tau
        -
        robot_.Vm_b*robot_.etha
        -
        robot_.F_b*robot_.etha
        )
        )(0,0);

        double dot_D = v_obj - robot_.etha(0);

        double dot_h = dot_D - tf*dot_v;

        double cbf_condition =
        dot_h + alpha*h;

        double dot_V =
        2*l*(dot_v);

        double clf_condition =
        dot_V
        + phi*l*l
        + sol.delta;

       RCLCPP_INFO(
            this->get_logger(),
            "idx=%zu x_ref=%.3f x=%.3f D=%.3f y_ref=%.3f y=%.3f theta_ref=%.3f theta=%.3f tau=[%.3f, %.3f] vel = %.3f vel_ref = %.3f omega = %.3f omega_ref = %.3f ",
            trajectory_index_, xi_[i], robot_.q(0), D, yi_[i], robot_.q(1), theta_d, robot_.q(2), 
            robot_.tau(0), robot_.tau(1), robot_.etha(0), etha_ref_ctrl(0), robot_.etha(1), etha_ref_ctrl(1)
        );
        

        clock_t end = clock();
        double time_ms = double(end - start) / CLOCKS_PER_SEC * 1000.0;
        //std::cout << "Process time: " << time_ms << " ms\n";
      
        
        std_msgs::msg::Float64MultiArray tau_msg;
        tau_msg.data = {
            robot_.tau(0),
            robot_.tau(1)
        };
        tau_publisher_->publish(tau_msg);

        std_msgs::msg::Float64MultiArray state_msg;
        state_msg.data = {
            robot_.q(0),       // x
            robot_.q(1),       // y
            robot_.q(2),       // theta
            robot_.etha(0),    // v
            robot_.etha(1),    // w
            D                  // distancia al objetivo
        };
        state_publisher_->publish(state_msg);
        

        std_msgs::msg::Float64MultiArray cbf_clf_msg;
        cbf_clf_msg.data = {
            h,             
            l * l,        
            cbf.bcbf,      
            clf.bclf,      
            sol.delta      
        };
        cbf_clf_publisher_->publish(cbf_clf_msg);
        if(file_.is_open())
        {
            file_
                << t << " "
                << robot_.q(0) << " "
                << robot_.q(1) << " "
                << robot_.q(2) << " "
                << robot_.etha(0) << " "
                << robot_.etha(1) << " "
                << D << " "
                << h << " "
                << l*l << " "
                << cbf.bcbf << " "
                << clf.bclf << " "
                << clf_condition << " "
                << cbf_condition << " "
                << sol.delta << " "
                << robot_.tau(0) << " "
                << robot_.tau(1)
                << std::endl;
        }


        UpdateQDot(&robot_); 
        
        if(D < 1.2)
        {
            trajectory_index_++;
        }
        
    }

   void odometryCallback(
        const std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if(msg->data.size() < 5)
            return;

        rclcpp::Time now = this->now();

        if(!first_odom_)
        {
            Ts_odom_ =
                (now - last_odom_time_).seconds();
        }
        else
        {
            first_odom_ = false;
        }

        last_odom_time_ = now;

        odometry_measurement_ <<
            msg->data[0],
            msg->data[1],
            msg->data[2];

        velocity_measurement_ <<
            msg->data[3],
            msg->data[4];

        odometry_received_ = true;
        new_odom_received_ = true;
    }

    double Ts_real;
    std::ofstream file_;
    rclcpp::Time last_odom_time_;
    double Ts_odom_ = 0.015;
    bool first_odom_ = true;
    rclcpp::Time last_control_time_;
    double Ts_control_ = 0.015;
    bool first_control_ = true;

    Eigen::Vector3d odometry_measurement_;
    Eigen::Vector2d velocity_measurement_ = Eigen::Vector2d::Zero();
    bool odometry_received_;
    bool new_odom_received_ = false;
    Eigen::Vector2d etha_ref_ctrl_prev = Eigen::Vector2d::Zero();

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
        pos_sub_;

    DynamicsModel robot_;

    std::vector<double> xi_;
    std::vector<double> yi_;
    std::vector<double> error;
    size_t              trajectory_index_;

    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr
        tau_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr
        state_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr
        cbf_clf_publisher_;

};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CbfClfNode>());
    rclcpp::shutdown();
    return 0;
}