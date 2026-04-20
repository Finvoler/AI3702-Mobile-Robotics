#include "ros/ros.h"
#include "std_msgs/String.h"                // keyboard_input definition
#include "geometry_msgs/Twist.h"            // cmd_vel definition

#define KEYBOARD_INPUT_TOPIC    "/turtle/keyboard_input"
#define CMD_VEL_TOPIC           "/turtle1/cmd_vel"

std::string key;

void keyboard_callback(const std_msgs::String::ConstPtr& msg){
    /* start complete your keyboard callback */
    key = msg->data;
    /* finish complete your keyboard callback */
}

const geometry_msgs::Twist velocity_cmd_set(float v_x, float v_y, float v_z,
    float w_x, float w_y, float w_z)
{
    geometry_msgs::Twist _msg;

    _msg.linear.x = v_x;
    _msg.linear.y = v_y;
    _msg.linear.z = v_z;
    _msg.angular.x = w_x;
    _msg.angular.y = w_y;
    _msg.angular.z = w_z;

    return _msg;
}

int main(int argc, char **argv){
    // ros init
    ros::init(argc, argv, "keyboard_controller");
    ros::NodeHandle nh;
    ros::Rate loop_rate(10);

    // keyboard input subscriber init
    ros::Subscriber keyboard_sub = nh.subscribe(KEYBOARD_INPUT_TOPIC, 10, keyboard_callback);
    
    // cmd velocity publisher init
    ros::Publisher cmd_pub = nh.advertise<geometry_msgs::Twist>(CMD_VEL_TOPIC, 10);

    // main loop
    while(ros::ok()){
        /* start complete your keyboard setting */
        geometry_msgs::Twist msg;
        // q for exit
        if(key == "q"){
            msg = velocity_cmd_set(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            cmd_pub.publish(msg); 
            usleep(500 * 1000);
            return 0;
        }
        // key value
        if(key == "UP"){
            msg = velocity_cmd_set(2.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            cmd_pub.publish(msg);
        }else if(key == "DOWN"){
            msg = velocity_cmd_set(-2.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            cmd_pub.publish(msg);
        }else if(key == "LEFT"){
            msg = velocity_cmd_set(0.0, 0.0, 0.0, 0.0, 0.0, 2.0);
            cmd_pub.publish(msg);
        }else if(key == "RIGHT"){    // std::cout << "enter key: [" << msg->data << std::endl;

            msg = velocity_cmd_set(0.0, 0.0, 0.0, 0.0, 0.0, -2.0);
            cmd_pub.publish(msg);
        }
        /* finish complete your keyboard setting*/
        
        // ros spin
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}