#include <bitset>
#include <string>
#include <tuple>
#include <memory>
#include <functional>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include <GeographicLib/UTMUPS.hpp>
#include <GeographicLib/Geodesic.hpp>
#include "std_msgs/msg/float64.hpp"
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <lanelet2_io/Io.h>
#include <lanelet2_projection/LocalCartesian.h>
#include "lanelet_map_msgs/srv/get_map.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;


class Local_tf_publisher : public rclcpp::Node {
    std::shared_ptr <tf2_ros::TransformBroadcaster> tf_broadcaster;

public:

    Local_tf_publisher() : Node("local_tf_publisher")
    {
        pDimensions = this->declare_parameter("map_dimensions", 2);

        ////////////// Subscriber //////////////


        client = this->create_client<lanelet_map_msgs::srv::GetMap>("get_map");
        while (!client->wait_for_service(1s)) {
            if (!rclcpp::ok()) {
                RCLCPP_ERROR(rclcpp::get_logger("rclcpp"),
                             "Interrupted while waiting for the service. Exiting.");
                exit(0);
            }
            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
        }
        auto request = std::make_shared<lanelet_map_msgs::srv::GetMap::Request>();

        auto t = client->async_send_request(request,
                                            std::bind(&Local_tf_publisher::map_callback, this, std::placeholders::_1));

        local_heading = this->create_publisher<std_msgs::msg::Float64>("local/heading", 1);
        local_position = this->create_publisher<geometry_msgs::msg::PointStamped>("local/position", 1);


        namesp = this->get_namespace();
        if(namesp != "/"){
            namesp += "/";
        }
        namesp = namesp.substr(1, namesp.size());
    }

    void init() {
        tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(
                this->shared_from_this()); //for correct position and rotation in rviz of the local/position
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_gps_position;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_gps_heading;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscription_veclocity;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr local_heading;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr local_position;
    rclcpp::Client<lanelet_map_msgs::srv::GetMap>::SharedPtr client;


    struct currPos {
        double lat = 91.0;
        double lon = 181.0;
        double ele = 0.0;
    } currPos;
    double gps_heading,local_heading_double;
    geometry_msgs::msg::PointStamped local_position_data;
    double gps_velocity_ms = 0;
    int pDimensions = 0;
    lanelet::Origin mapOrigin;
    std::string namesp;


    void map_callback(
        rclcpp::Client<lanelet_map_msgs::srv::GetMap>::SharedFuture future) {
        auto status = future.wait_for(1s);
        if (status == std::future_status::ready) {
            auto t = future.get()->origin;
            lanelet::GPSPoint tmp;
            tmp.lat = t.x;
            tmp.lon = t.y;
            tmp.ele = t.z;
            this->mapOrigin = lanelet::Origin(tmp);


            sub_gps_position = create_subscription<sensor_msgs::msg::NavSatFix>("gps/fix", 1, std::bind(&Local_tf_publisher::gps_navsat_callback, this, _1));
            sub_gps_heading = create_subscription<std_msgs::msg::Float64>("gps/heading", 1, std::bind(&Local_tf_publisher::gps_heading_callback, this, _1)); //gps_heading
            subscription_veclocity = this->create_subscription<std_msgs::msg::Float64>("gps/velocity", 10, std::bind(&Local_tf_publisher::gps_velocity_callback, this, std::placeholders::_1));
        } else {
            RCLCPP_ERROR(this->get_logger(), "service response not ready");
        }
    }


    void gps_heading_callback(const std_msgs::msg::Float64::SharedPtr msg) {
        gps_heading = msg->data;
        double heading = 90.0 - msg->data;
        if (heading < 0.0) {
            heading += 360.0;
        }
        std_msgs::msg::Float64 local_heading_data;
        local_heading_data.data = heading;
        local_heading->publish(local_heading_data);
        local_heading_double = heading;

        geometry_msgs::msg::TransformStamped t;

        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = namesp + "base_link";
        t.child_frame_id = namesp + "local/heading";


        t.transform.translation.x = 0.0;
        t.transform.translation.y = 0.0;
        t.transform.translation.z = 0.0;


        tf2::Quaternion q;
        q.setRPY(0, 0,tf2Radians(local_heading_data.data));
        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();

        // Send the transformation
        tf_broadcaster->sendTransform(t);



    }

    void setup() {
        mapOrigin = lanelet::Origin({currPos.lat, currPos.lon, currPos.ele});
    }

    void gps_navsat_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        RCLCPP_DEBUG_STREAM(get_logger(), std::setprecision(9) << "gps_callback: lat:" << msg->latitude << ", lon:" << msg->longitude);
        if (msg->latitude < -90 || msg->latitude > 90) {
            std::cout << "GPS data Lat error" << std::endl;
            return;
        }
        if (msg->longitude < -180 || msg->longitude > 180) {
            std::cout << "GPS data Lon error" << std::endl;
            return;
        }

        currPos.lat = msg->latitude;
        currPos.lon = msg->longitude;
        currPos.ele = 0.0;
        if (pDimensions == 3) {
            currPos.ele = msg->altitude;
        }

        lanelet::GPSPoint gpsPoint;
        gpsPoint.lat = currPos.lat;
        gpsPoint.lon = currPos.lon;
        gpsPoint.ele = currPos.ele;

        // publish curr_pos in loc_cart
        lanelet::BasicPoint3d curr_pos_loc_cart = lanelet::projection::LocalCartesianProjector(mapOrigin).forward(gpsPoint);
        local_position_data.header.stamp = this->now();
        local_position_data.header.frame_id = namesp + "base_link";
        local_position_data.point.x = curr_pos_loc_cart.x();
        local_position_data.point.y = curr_pos_loc_cart.y();
        local_position_data.point.z = curr_pos_loc_cart.z();
        local_position->publish(local_position_data);


        tf2::Quaternion quat;
        quat.setRPY(0, 0, (local_heading_double) / 180.0 * M_PI);
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = this->now();
        tf.header.frame_id = namesp + "base_link";
        tf.child_frame_id = namesp + "local/position";
        tf.transform.translation.x = local_position_data.point.x;
        tf.transform.translation.y = local_position_data.point.y;
        tf.transform.translation.z = local_position_data.point.z;
        tf.transform.rotation.x = quat.x();
        tf.transform.rotation.y = quat.y();
        tf.transform.rotation.z = quat.z();
        tf.transform.rotation.w = quat.w();
        tf_broadcaster->sendTransform(tf);
        std::cout << "send transform!" << std::endl;
    }
    
    void gps_velocity_callback(std_msgs::msg::Float64::SharedPtr msg){
        gps_velocity_ms = msg->data / 3.6;
        geometry_msgs::msg::TransformStamped t;

        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = namesp + "local/heading";
        t.child_frame_id = namesp + "local/velocity";


        t.transform.translation.x = msg->data / 3.6;
        t.transform.translation.y = 0.0;
        t.transform.translation.z = 0.0;


        tf2::Quaternion q;
        q.setRPY(0, 0, 0);
        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();

        // Send the transformation
        tf_broadcaster->sendTransform(t);
    }

};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    std::shared_ptr <Local_tf_publisher> tfNode = std::make_shared<Local_tf_publisher>();
    tfNode->init();
    rclcpp::spin(tfNode);
    rclcpp::shutdown();
    return 0;
}