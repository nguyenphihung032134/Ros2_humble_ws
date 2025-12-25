#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <termios.h>
#include <unistd.h>

#include <thread>
#include <atomic>
#include <chrono>

class ArrowKeyTeleop : public rclcpp::Node
{
public:
    ArrowKeyTeleop() : Node("arrow_key_teleop"), running_(true)
    {
        /* ===== PARAMETERS ===== */
        declare_parameter<double>("linear_speed", 0.2);
        declare_parameter<double>("angular_speed", 0.5);
        declare_parameter<double>("pub_rate", 30.0);

        linear_speed_  = get_parameter("linear_speed").as_double();
        angular_speed_ = get_parameter("angular_speed").as_double();
        pub_rate_      = get_parameter("pub_rate").as_double();

        pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        setupTerminal();

        /* ===== KEYBOARD THREAD ===== */
        key_thread_ = std::thread(&ArrowKeyTeleop::keyboardLoop, this);

        /* ===== ROS TIMER ===== */
        auto period = std::chrono::duration<double>(1.0 / pub_rate_);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(period),
            std::bind(&ArrowKeyTeleop::publishLoop, this));

        RCLCPP_INFO(get_logger(),
            "\nArrow key teleop\n"
            "↑ ↓ ← → : move\n"
            "SPACE or 's' : STOP\n"
            "rate=%.1f Hz",
            pub_rate_);
    }

    ~ArrowKeyTeleop()
    {
        running_ = false;
        if (key_thread_.joinable())
            key_thread_.join();

        restoreTerminal();
        publishStop();
    }

private:
    /* ================= TERMINAL ================= */
    struct termios old_tio_;

    void setupTerminal()
    {
        tcgetattr(STDIN_FILENO, &old_tio_);
        termios new_tio = old_tio_;
        new_tio.c_lflag &= ~(ICANON | ECHO);
        tcsetattr(STDIN_FILENO, TCSANOW, &new_tio);
    }

    void restoreTerminal()
    {
        tcsetattr(STDIN_FILENO, TCSANOW, &old_tio_);
    }

    /* ================= KEYBOARD THREAD ================= */
    void keyboardLoop()
    {
        while (running_)
        {
            char c;
            if (read(STDIN_FILENO, &c, 1) <= 0)
                continue;

            /* ===== STOP KEYS ===== */
            if (c == ' ' || c == 's' || c == 'S')
            {
                lin_ = 0.0;
                ang_ = 0.0;
                continue;
            }

            /* ===== ARROW KEYS ===== */
            if (c == '\033') // ESC sequence
            {
                char seq[2];
                if (read(STDIN_FILENO, &seq[0], 1) <= 0 ||
                    read(STDIN_FILENO, &seq[1], 1) <= 0)
                {
                    continue;
                }

                if (seq[0] == '[')
                {
                    switch (seq[1])
                    {
                    case 'A': lin_ =  linear_speed_; ang_ = 0.0; break; // ↑
                    case 'B': lin_ = -linear_speed_; ang_ = 0.0; break; // ↓
                    case 'C': lin_ = 0.0; ang_ = -angular_speed_; break; // →
                    case 'D': lin_ = 0.0; ang_ =  angular_speed_; break; // ←
                    default: break;
                    }
                }
            }
        }
    }

    /* ================= ROS TIMER ================= */
    void publishLoop()
    {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x  = lin_.load();
        cmd.angular.z = ang_.load();
        pub_->publish(cmd);
    }

    void publishStop()
    {
        geometry_msgs::msg::Twist stop;
        pub_->publish(stop);
    }

private:
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::thread key_thread_;
    std::atomic<bool> running_;

    std::atomic<double> lin_{0.0};
    std::atomic<double> ang_{0.0};

    double linear_speed_;
    double angular_speed_;
    double pub_rate_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArrowKeyTeleop>());
    rclcpp::shutdown();
    return 0;
}
