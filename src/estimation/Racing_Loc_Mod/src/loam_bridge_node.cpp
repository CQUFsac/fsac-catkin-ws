/**
 * loam_bridge_node.cpp
 * 
 * 桥接节点：将 LOAM + EKF 融合后的 Odometry 转换为 racing_loc_mod::VehicleState
 * 
 * 订阅: /odometry/filtered (robot_localization EKF 输出)
 *        或直接订阅 /integrated_to_init (LOAM 原始输出，无EKF模式)
 * 发布: /localization/vehicle_state (racing_loc_mod::VehicleState)
 */

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>
#include <tf/transform_broadcaster.h>
#include <racing_loc_mod/VehicleState.h>

class LoamBridgeNode
{
public:
    LoamBridgeNode() : nh_("~"), last_speed_(0.0)
    {
        // 获取参数
        std::string odom_topic;
        nh_.param<std::string>("odom_topic", odom_topic, "/odometry/filtered");
        nh_.param<bool>("use_ekf", use_ekf_, true);
        nh_.param<double>("speed_filter_alpha", speed_filter_alpha_, 0.3);  // 低通滤波系数
        nh_.param<std::string>("base_frame_id", base_frame_id_, "base_link");

        // 订阅 EKF 融合后的里程计（或 LOAM 原始输出）
        sub_odom_ = nh_.subscribe<nav_msgs::Odometry>(
            odom_topic, 10, &LoamBridgeNode::odomCallback, this);

        // 发布 VehicleState
        pub_vehicle_state_ = nh_.advertise<racing_loc_mod::VehicleState>(
            "/localization/vehicle_state", 10);

        // TF 广播器（将 LOAM 的 camera_init → camera 转换为 odom → base_link）
        publish_tf_ = true;
        nh_.param<bool>("publish_tf", publish_tf_, true);

        ROS_INFO("[LoamBridgeNode] Initialized");
        ROS_INFO("[LoamBridgeNode] Subscribing to: %s", odom_topic.c_str());
        ROS_INFO("[LoamBridgeNode] Use EKF: %s", use_ekf_ ? "true" : "false");
        ROS_INFO("[LoamBridgeNode] Publishing: /localization/vehicle_state");
    }

private:
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {
        racing_loc_mod::VehicleState state;
        state.header = msg->header;
        state.header.frame_id = base_frame_id_;

        // 位置 (2D)
        state.x = msg->pose.pose.position.x;
        state.y = msg->pose.pose.position.y;

        // 四元数 → 欧拉角
        tf::Quaternion quat;
        tf::quaternionMsgToTF(msg->pose.pose.orientation, quat);
        double roll, pitch, yaw;
        tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);

        state.yaw = static_cast<float>(yaw);

        // 速度（从 Odometry twist 中提取）
        float vx = msg->twist.twist.linear.x;
        float vy = msg->twist.twist.linear.y;
        float speed = std::sqrt(vx * vx + vy * vy);

        // 低通滤波平滑速度
        speed = speed_filter_alpha_ * speed + (1.0 - speed_filter_alpha_) * last_speed_;
        last_speed_ = speed;

        state.vx = vx;
        state.vy = vy;
        state.speed = speed;

        // 角速度
        state.yaw_rate = msg->twist.twist.angular.z;

        // 加速度（Odometry 中通常没有，设为 0，由下游 EKF 补充）
        state.ax = 0.0;
        state.ay = 0.0;

        pub_vehicle_state_.publish(state);

        // 发布 TF: odom → base_link
        if (publish_tf_)
        {
            tf::StampedTransform transform;
            transform.stamp_ = msg->header.stamp;
            transform.frame_id_ = "odom";
            transform.child_frame_id_ = base_frame_id_;
            transform.setOrigin(tf::Vector3(state.x, state.y, 0.0));
            transform.setRotation(quat);
            tf_broadcaster_.sendTransform(transform);
        }
    }

    ros::NodeHandle nh_;
    ros::Subscriber sub_odom_;
    ros::Publisher pub_vehicle_state_;
    tf::TransformBroadcaster tf_broadcaster_;

    bool use_ekf_;
    bool publish_tf_;
    double speed_filter_alpha_;
    float last_speed_;
    std::string base_frame_id_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "loam_bridge_node");
    LoamBridgeNode node;
    ros::spin();
    return 0;
}