#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"

#include "robot_hardware_interface/MotorController.hpp"

#include <boost/asio.hpp>
#include <chrono>
#include <thread>
#include <atomic>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <termios.h>
#include <cmath>

using namespace std::chrono_literals;
namespace asio = boost::asio;

/* ============================================================
 *  ROBOT CONTROL NODE
 * ============================================================*/
class RobotControlNode : public rclcpp::Node
{
public:
    RobotControlNode()
        : Node("robot_control_interface"),
          io_(),
          serial_(io_)
    {
        /* ================= PARAMETERS ================= */
        this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
        this->declare_parameter<int>("baud_rate", 115200);       // Tốc độ baud
        this->declare_parameter<double>("encoder_rate", 50.0);   // Tham số tần số đọc encoder 
        this->declare_parameter<double>("velocity_rate", 35.0);  // Tham số tần số gửi vận tốc
        this->declare_parameter<double>("velocity_timeout", 1.0); // Timeout vận tốc (giây)

        this->declare_parameter<double>("wheel_radius", 0.062);  // Bán kính bánh xe 
        this->declare_parameter<double>("wheel_base", 0.35);     // khoảng cách 2 bánh xe 
        this->declare_parameter<int>("ticks_per_rev", 600);      // số xung trên 1 vòng bánh xe 
        this->declare_parameter<bool>("debug_mode", false);      // chế độ debug
        this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
        this->declare_parameter<std::string>("encoder_topic", "/wheel_encoder");

        /* ================= LOAD PARAMETERS ================= */
        serial_port_     = this->get_parameter("serial_port").as_string();
        baud_rate_       = this->get_parameter("baud_rate").as_int();
        encoder_rate_    = this->get_parameter("encoder_rate").as_double();
        velocity_rate_   = this->get_parameter("velocity_rate").as_double();
        velocity_timeout_= this->get_parameter("velocity_timeout").as_double();
        wheel_radius_    = this->get_parameter("wheel_radius").as_double();
        wheel_base_      = this->get_parameter("wheel_base").as_double();
        ticks_per_rev_   = this->get_parameter("ticks_per_rev").as_int();
        debug_mode_      = this->get_parameter("debug_mode").as_bool();

        cmd_vel_topic_   = this->get_parameter("cmd_vel_topic").as_string();
        encoder_topic_   = this->get_parameter("encoder_topic").as_string();

        /* ================= SERIAL ================= */
        openSerial();
        
        /* ================= SEN RESET COUNT ENCODER ================= */
        resetCountEncoder();

        /* ================= ROS ================= */
        encoder_pub_ = create_publisher<std_msgs::msg::String>(
            encoder_topic_, 1);

        cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_topic_, 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                this->cmdVelCallback(msg);
            });

        motor_ = std::make_shared<MotorController>();

        /* ================= KHỞI TẠO CÁC THREAD RIÊNG BIỆT ================= */
        
        // Thread đọc encoder từ serial
        encoder_read_thread_ = std::thread(&RobotControlNode::encoderReadLoop, this);
        
        // Thread xử lý và gửi vận tốc và đọc vận tốc từ ROS
        velocity_send_thread_ = std::thread(&RobotControlNode::velocitySendLoop, this);

        RCLCPP_INFO(this->get_logger(), "Robot control interface started");
        RCLCPP_INFO(this->get_logger(), "Serial port: %s, Baud rate: %d", serial_port_.c_str(), baud_rate_);
        RCLCPP_INFO(this->get_logger(), "Velocity send rate: %.1f Hz", velocity_rate_);
        RCLCPP_INFO(this->get_logger(), "Encoder read rate: %.1f Hz", encoder_rate_);
        RCLCPP_INFO(this->get_logger(), "Velocity timeout: %.1f seconds", velocity_timeout_);
    }

    ~RobotControlNode()
    {
        stop_flag_ = true;
        io_.stop();
        
        // Đánh thức tất cả các thread đang đợi
        {
            std::lock_guard<std::mutex> lock(velocity_mutex_);
            velocity_cv_.notify_all();
        }
        
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            command_cv_.notify_all();
        }

        // Đợi tất cả các thread kết thúc
        if (encoder_read_thread_.joinable())
            encoder_read_thread_.join();
            
        if (velocity_send_thread_.joinable())
            velocity_send_thread_.join();

        // Gửi lệnh dừng trước khi đóng
        sendStopCommand();
        std::this_thread::sleep_for(100ms);

        if (serial_.is_open())
            serial_.close();
            
        RCLCPP_INFO(this->get_logger(), "Robot control interface stopped");
    }

private:
    /* ============================================================
     *  SERIAL OPEN
     * ============================================================*/
    void openSerial()
    {
        boost::system::error_code ec;

        serial_.open(serial_port_, ec);
        if (ec)
        {
            RCLCPP_ERROR(this->get_logger(), "Cannot open serial port: %s", ec.message().c_str());
            throw std::runtime_error("Cannot open serial port");
        }

        serial_.set_option(asio::serial_port_base::baud_rate(baud_rate_));
        serial_.set_option(asio::serial_port_base::character_size(8));
        serial_.set_option(asio::serial_port_base::parity(
            asio::serial_port_base::parity::none));
        serial_.set_option(asio::serial_port_base::stop_bits(
            asio::serial_port_base::stop_bits::one));
        serial_.set_option(asio::serial_port_base::flow_control(
            asio::serial_port_base::flow_control::none));

        tcflush(serial_.native_handle(), TCIFLUSH);
        serial_connected_ = true;
        
        RCLCPP_INFO(this->get_logger(), "Serial port opened: %s", serial_port_.c_str());
    }

     /* ============================================================
     *  GUI LENH RESET COUNT ENCODER
     * ============================================================*/
    void resetCountEncoder(){
        if (!serial_connected_) return;
        
        uint8_t tx[10];
        motor_->buildResetEncoder(tx);
        
        try
        {
            asio::write(serial_, asio::buffer(tx, 10));

            RCLCPP_INFO(this->get_logger(), "Reset count encoder ok");
            
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to send reset count encoder: %s", e.what());
            serial_connected_ = false;
        }

    }


    /* ============================================================
     *  KINEMATICS: v,w -> RPM
     * ============================================================*/
    void velocityToRPM(double v, double w, int &rpm_l, int &rpm_r)
    {
        double v_l = v - (w * wheel_base_ / 2.0);
        double v_r = v + (w * wheel_base_ / 2.0);

        // Chuyển sang RPM và làm tròn
        rpm_l = static_cast<int>(std::round((v_l / (2.0 * M_PI * wheel_radius_)) * 60.0));
        rpm_r = static_cast<int>(std::round((v_r / (2.0 * M_PI * wheel_radius_)) * 60.0));
        
        // Giới hạn RPM nếu cần (tùy chọn)
        const int MAX_RPM = 180; // Giới hạn RPM tối đa
        rpm_l = std::max(std::min(rpm_l, MAX_RPM), -MAX_RPM);
        rpm_r = std::max(std::min(rpm_r, MAX_RPM), -MAX_RPM);
    }

    /* ============================================================
     *  CMD_VEL CALLBACK - chỉ lưu giá trị mới nhất
     * ============================================================*/
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(velocity_mutex_);
        
        // Lưu giá trị vận tốc mới nhất
        target_linear_ = msg->linear.x;
        target_angular_ = msg->angular.z;
        last_velocity_time_ = std::chrono::steady_clock::now();
        
        // Đánh dấu có dữ liệu mới
        new_velocity_data_ = true;
        
        // Đánh thức thread gửi vận tốc
        velocity_cv_.notify_one();
        
        RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 500,
            "New velocity: linear=%.3f m/s, angular=%.3f rad/s", 
            target_linear_, target_angular_);
    }

    /* ============================================================
     *  THREAD GỬI VẬN TỐC VÀ ĐỌC VẬN TỐC TỪ ROS
     * ============================================================*/
    void velocitySendLoop()
    {
        RCLCPP_INFO(this->get_logger(), "Velocity send thread started");
        
        auto last_send_time = std::chrono::steady_clock::now();
        bool is_first_loop = true;
        
        while (rclcpp::ok() && !stop_flag_)
        {
            std::unique_lock<std::mutex> lock(velocity_mutex_);
            
            // Kiểm tra timeout vận tốc (safety)
            auto now = std::chrono::steady_clock::now();
            auto velocity_timeout = std::chrono::duration<double>(now - last_velocity_time_).count();
            
            // Nếu không nhận được vận tốc mới trong timeout, dừng robot
            if (velocity_timeout > velocity_timeout_ && !is_first_loop)
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "No velocity command for %.1f seconds, stopping robot", velocity_timeout);
                target_linear_ = 0.0;
                target_angular_ = 0.0;
                new_velocity_data_ = true; // Đánh dấu để gửi lệnh dừng
                last_velocity_time_ = now;
            }
            
            is_first_loop = false;
            
            // Chờ có dữ liệu vận tốc mới hoặc đến thời gian gửi
            bool has_new_data = velocity_cv_.wait_for(lock, 
                std::chrono::duration<double>(1.0 / velocity_rate_), 
                [this]() { 
                    return new_velocity_data_ || stop_flag_; 
                });
            
            if (stop_flag_) break;
            
            // Kiểm tra xem đã đến thời gian gửi chưa
            auto time_since_last_send = std::chrono::duration<double>(now - last_send_time).count();
            
            if (has_new_data || time_since_last_send >= (1.0 / velocity_rate_))
            {
                // Nếu có dữ liệu mới, cập nhật thời gian
                if (has_new_data) {
                    last_velocity_time_ = now;
                }
                
                // Reset flag
                new_velocity_data_ = false;
                
                // Lấy giá trị vận tốc hiện tại
                double linear = target_linear_;
                double angular = target_angular_;
                
                lock.unlock();
                
                // Tính toán RPM
                int rpm_l, rpm_r;
                velocityToRPM(linear, angular, rpm_l, rpm_r);
                
                // Gửi lệnh vận tốc
                sendVelocityCommandWithRetry(rpm_l, rpm_r);
                last_send_time = now;
                
                // Log thông tin
                RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Velocity sent: linear=%.3f, angular=%.3f -> L=%d, R=%d RPM", 
                    linear, angular, rpm_l, rpm_r);
            }
        }

        RCLCPP_INFO(this->get_logger(), "Velocity send thread stopped");
    }

    /* ============================================================
     *  GỬI LỆNH VẬN TỐC VỚI CƠ CHẾ THỬ LẠI
     * ============================================================*/
    void sendVelocityCommandWithRetry(int rpm_l, int rpm_r)
    {
        if (!serial_connected_) return;
        
        // Lần thử 1: Thử gửi ngay lập tức
        if (!serial_busy_.load())
        {
            serial_busy_ = true;
            sendVelocityCommand(rpm_l, rpm_r);
            serial_busy_ = false;
            return; // Thành công
        }
        
        // Lần thử 2 (retry): Đợi 5ms rồi thử lại
        std::this_thread::sleep_for(5ms);

        if (!serial_busy_.load())
        {
            serial_busy_ = true;
            sendVelocityCommand(rpm_l, rpm_r);
            serial_busy_ = false;
            return; // Thành công sau retry
        }
        
        // Cả 2 lần đều thất bại
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,  
            "Serial busy, dropped velocity command: L=%d, R=%d RPM", rpm_l, rpm_r);
    }
           
    /* ============================================================
     *  GỬI LỆNH VẬN TỐC
     * ============================================================*/
    void sendVelocityCommand(int rpm_l, int rpm_r)
    {
        if (!serial_connected_) return;
        
        uint8_t tx[10];
        motor_->buildSpeedFrame(rpm_l, rpm_r, tx);
        
        try
        {
            asio::write(serial_, asio::buffer(tx, 10));
            current_rpm_l_ = rpm_l;
            current_rpm_r_ = rpm_r;
            
            RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                "Sent velocity command: L=%d RPM, R=%d RPM", rpm_l, rpm_r);
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to send velocity: %s", e.what());
            serial_connected_ = false;
        }
    }

    /* ============================================================
     *  GỬI LỆNH DỪNG
     * ============================================================*/
    void sendStopCommand()
    {
        if (!serial_connected_) return;
        
        uint8_t tx[10];
        motor_->buildSpeedFrame(0, 0, tx);
        
        try
        {
            asio::write(serial_, asio::buffer(tx, 10));
            current_rpm_l_ = 0;
            current_rpm_r_ = 0;
            RCLCPP_INFO(this->get_logger(), "Sent stop command");
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to send stop: %s", e.what());
        }
    }

    /* ============================================================
     *  THREAD ĐỌC ENCODER
     * ============================================================*/
    void encoderReadLoop()
    {
        RCLCPP_INFO(this->get_logger(), "Encoder read thread started");
        
        rclcpp::Rate rate(encoder_rate_);
        
        while (rclcpp::ok() && !stop_flag_)
        {
            if (!serial_connected_)
            {
                // Thử kết nối lại nếu mất kết nối
                if (reconnect_attempts_ < 3)
                {
                    try
                    {
                        openSerial();
                        reconnect_attempts_ = 0;
                        RCLCPP_INFO(this->get_logger(), "Serial reconnected");
                    }
                    catch (...)
                    {
                        reconnect_attempts_++;
                        int attempts = reconnect_attempts_.load();
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                            "Failed to reconnect serial, attempt %d/3", attempts);
                    }
                }
                rate.sleep();
                continue;
            }
            
            // Gửi yêu cầu đọc encoder
            if (sendEncoderRequest())
            {
                // Đọc phản hồi
                readEncoderResponse();
            }
            
            rate.sleep();
        }
        
        RCLCPP_INFO(get_logger(), "Encoder read thread stopped");
    }

    /* ============================================================
     *  GỬI YÊU CẦU ĐỌC ENCODER
     * ============================================================*/
    bool sendEncoderRequest()
    {
        if (!serial_connected_) return false;
        
        uint8_t tx[10];
        motor_->buildRequestEncoderFrame(tx);
        
        try
        {
            serial_busy_ = true;
            asio::write(serial_, asio::buffer(tx, 10));
            serial_busy_ = false;
            return true;
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Failed to send encoder request: %s", e.what());
            serial_connected_ = false;
            serial_busy_ = false;
            return false;
        }
    }

    /* ============================================================
     *  ĐỌC PHẢN HỒI ENCODER
     * ============================================================*/
    void readEncoderResponse()
    {
        uint8_t rx[10];
        
        if (!readExactFrame(rx, 10))
        {
            RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "No encoder response or timeout");
            return;
        }
        
        int32_t left = 0, right = 0;
        if (motor_->parseEncoderFrame(rx, left, right))
        {
            // Tính toán vận tốc thực tế từ encoder (nếu cần)
            // double left_rpm = (left * 60.0) / ticks_per_rev_;
            // double right_rpm = (right * 60.0) / ticks_per_rev_;
            
            // Xuất bản encoder data
            std_msgs::msg::String msg;
            msg.data = std::to_string(left) + "," + std::to_string(right);
            encoder_pub_->publish(msg);
            
            // Log thông tin
            if(debug_mode_){
                RCLCPP_INFO_THROTTLE(
                this->get_logger(), *this->get_clock(),
                static_cast<int>(1000.0 / encoder_rate_),
                "Encoder: L=%d, R=%d | Target RPM: L=%d, R=%d",
                left, right, current_rpm_l_, current_rpm_r_);
            }
            
        }
        else
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Failed to parse encoder frame");
        }
    }

    /* ============================================================
     *  ĐỌC FRAME TỪ SERIAL
     * ============================================================*/
    bool readExactFrame(uint8_t *frame, size_t size)
    {
        uint8_t b;
        
        // Tìm byte bắt đầu frame (0xAA)
        for (int attempt = 0; attempt < 5; ++attempt)
        {
            if (!readByteWithTimeout(&b, 20))
                return false;
                
            if (b == 0xAA)
            {
                frame[0] = b;
                break;
            }
            
            if (attempt == 4)
                return false;
        }
        
        // Đọc phần còn lại của frame
        return readBytesWithTimeout(frame + 1, size - 1, 50);
    }

    bool readByteWithTimeout(uint8_t *buf, int timeout_ms)
    {
        asio::deadline_timer timer(io_);
        bool timeout = false;
        boost::system::error_code ec;
        size_t bytes = 0;

        timer.expires_from_now(boost::posix_time::milliseconds(timeout_ms));
        timer.async_wait([&](const boost::system::error_code &e) {
            if (!e) { timeout = true; serial_.cancel(); }
        });

        asio::async_read(serial_, asio::buffer(buf, 1),
            [&](const boost::system::error_code &e, size_t n) {
                ec = e; bytes = n; timer.cancel();
            });

        io_.reset();
        io_.run();

        return (!timeout && !ec && bytes == 1);
    }

    bool readBytesWithTimeout(uint8_t *buf, size_t len, int timeout_ms)
    {
        asio::deadline_timer timer(io_);
        bool timeout = false;
        boost::system::error_code ec;
        size_t bytes = 0;

        timer.expires_from_now(boost::posix_time::milliseconds(timeout_ms));
        timer.async_wait([&](const boost::system::error_code &e) {
            if (!e) { timeout = true; serial_.cancel(); }
        });

        asio::async_read(serial_, asio::buffer(buf, len),
            [&](const boost::system::error_code &e, size_t n) {
                ec = e; bytes = n; timer.cancel();
            });

        io_.reset();
        io_.run();

        return (!timeout && !ec && bytes == len);
    }

private:
    /* ================= PARAMETERS ================= */
    std::string serial_port_, cmd_vel_topic_, encoder_topic_;
    int baud_rate_, ticks_per_rev_;
    double encoder_rate_, velocity_rate_, wheel_radius_, wheel_base_, velocity_timeout_;
    bool debug_mode_;

    /* ================= ROS ================= */
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr encoder_pub_;
    std::shared_ptr<MotorController> motor_;

    /* ================= SERIAL ================= */
    asio::io_context io_;
    asio::serial_port serial_;
    
    /* ================= THREADS ================= */
    std::thread encoder_read_thread_;     // Đọc encoder từ serial
    std::thread velocity_send_thread_;    // Gửi vận tốc  đọc vận tốc từ cmd_vel

    /* ================= SYNCHRONIZATION ================= */
    std::mutex velocity_mutex_;
    std::condition_variable velocity_cv_;
    std::mutex command_mutex_;
    std::condition_variable command_cv_;
    
    /* ================= DATA ================= */
    double target_linear_{0.0};
    double target_angular_{0.0};
    int current_rpm_l_{0};
    int current_rpm_r_{0};
    std::chrono::steady_clock::time_point last_velocity_time_;
    
    /* ================= ATOMIC FLAGS ================= */
    std::atomic<bool> serial_busy_{false};
    std::atomic<bool> serial_connected_{true};
    std::atomic<bool> stop_flag_{false};
    std::atomic<bool> new_velocity_data_{false};
    std::atomic<int> reconnect_attempts_{0};
};

/* ============================================================
 *  MAIN
 * ============================================================*/
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    
    // Thực hiện task chính 
    try
    {
        auto node = std::make_shared<RobotControlNode>();
        rclcpp::spin(node);
    }
    // xử lý nếu có lỗi 
    catch (const std::exception& e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("robot_control"), 
            "Exception in RobotControlNode: %s", e.what());
        return 1;
    }
    catch (...)
    {
        RCLCPP_FATAL(rclcpp::get_logger("robot_control"), 
            "Unknown exception in RobotControlNode");
        return 1;
    }
    
    // Kết thúc ROS 
    rclcpp::shutdown();
    return 0;
}