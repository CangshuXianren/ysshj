#include "yolov8_lib.h"
#include "BYTETracker.h"

#include <fstream>
#include <sstream>

//ROSNODE
#include<ros/ros.h>
#include<cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include<geometry_msgs/PointStamped.h>
#include <quadrotor_msgs/BoundingBox.h>

float scorethreshold=0.4f;
float costthreshold=0.8f;

std::vector<std::string> class_names;

// std::vector<int>  trackClasses {0, 1, 2, 3, 5, 7};  // person, bicycle, car, motorcycle, bus, truck
std::vector<int>  trackClasses {0};  // person
// std::vector<int>  trackClasses {0,2,28,39,63,73};
// std::vector<int> trackClasses;
ros::Publisher *detection_msg_pub_ptr=nullptr;
ros::Publisher *detection_image_pub_ptr=nullptr;

std::string trtFile = std::string(ROOT_DIR) + "engine/yolov8.engine";
YoloDetecter detecter(trtFile);

// ByteTrack tracker
BYTETracker tracker(30.0f, 30);
bool isTrackingClass(int class_id){
	for (auto& c : trackClasses){
		if (class_id == c) return true;
	}
	return false;
}

void loadClassNames(const std::string& filename, std::vector<std::string>& class_names) {
    std::ifstream file(filename); // 打开文件
    if (file.is_open()) {
        std::string line;
        while (getline(file, line)) {
            // 去除每行末尾的换行符
            line.erase(std::remove(line.begin(), line.end(), '\n'), line.end());
            class_names.push_back(line); // 添加到列表中
        }
        file.close(); // 关闭文件
    } else {
        std::cerr << "Unable to open file: " << filename << std::endl;
    }
}

void imageCallback(const sensor_msgs::ImageConstPtr& msg)
{
    try
    {
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat img = cv_ptr->image;
        
        // yolo inference
        std::vector<DetectResult> res = detecter.inference(img);

        // yolo output format to bytetrack input format, and filter bbox by class id
        std::vector<Object> objects;
        for (size_t j = 0; j < res.size(); j++)
        {
            cv::Rect r = res[j].tlwh;
            float conf = (float)res[j].conf;
            int class_id = (int)res[j].class_id;

            if (isTrackingClass(class_id))
            {
                cv::Rect_<float> rect((float)r.x, (float)r.y, (float)r.width, (float)r.height);
                Object obj {rect, class_id, conf};
                objects.push_back(obj);
            }
        }

        // track
        std::vector<STrack> output_stracks = tracker.update(objects);

        for (size_t i = 0; i < output_stracks.size(); i++)
        {


            std::vector<float> tlwh = output_stracks[i].tlwh;
            // bool vertical = tlwh[2] / tlwh[3] > 3.0;
            // if (tlwh[2] * tlwh[3] > 20 && !vertical && output_stracks[i].score > scorethreshold)
            if (tlwh[2] * tlwh[3] > 20  && output_stracks[i].score > scorethreshold)
                {
                std::string class_name = (output_stracks[i].class_id< class_names.size()) ? class_names[output_stracks[i].class_id] : "Unknown";
                cv::Scalar s = tracker.get_color(output_stracks[i].track_id);
                // std::string text = class_name + " : " + cv::format("%.2f", output_stracks[i].score);
                std::string text = class_name ;
                cv::putText(img, text, cv::Point(tlwh[0], tlwh[1] - 5), 
                            0, 0.6, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
                cv::rectangle(img, cv::Rect(tlwh[0], tlwh[1], tlwh[2], tlwh[3]), s, 2);
            int x_min=tlwh[0];
            int y_min=tlwh[1];
            int x_max=tlwh[0]+tlwh[2];
            int y_max=tlwh[1]+tlwh[3];
            quadrotor_msgs::BoundingBox box_msg;
            box_msg.id=output_stracks[i].track_id;
            box_msg.probability=output_stracks[i].score;
            box_msg.xmin=x_min;
            box_msg.ymin=y_min;
            box_msg.xmax=x_max;
            box_msg.ymax=y_max;
            
            detection_msg_pub_ptr->publish(box_msg);
            ROS_INFO("X:%.2ld,Y:%.2ld,Z:%.2f,TimeStamp:%d",box_msg.xmin, box_msg.ymin, box_msg.probability,ros::Time::now().sec);
              }
        }
        // Write or display the image here if needed
        sensor_msgs::ImagePtr msg = cv_bridge::CvImage(std_msgs::Header(), "bgr8",img).toImageMsg();
        detection_image_pub_ptr->publish(*msg);
        // The modified image is now in img
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("Could not convert from '%s' to 'bgr8'.", msg->encoding.c_str());
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "image_listener");
    ros::NodeHandle nh;

    // for (int i = 0; i < 80; ++i) {
    // trackClasses.push_back(i);
    // }
    loadClassNames("/home/nv/bit_hrws/src/bag_detection/yolov8_bytetrack/coco_80_labels_list.txt", class_names);

    // ros::Subscriber sub = nh.subscribe<sensor_msgs::Image>("/camera/color/image_raw", 5, imageCallback);
    ros::Subscriber sub = nh.subscribe<sensor_msgs::Image>("/ant01/camera/infra1/image_rect_raw", 5, imageCallback);
    ros::Publisher detection_msg_pub=nh.advertise<quadrotor_msgs::BoundingBox>("/yolov8/detections",5);
    ros::Publisher detection_image_pub=nh.advertise<sensor_msgs::Image>("/yolov8/detections_image",5);
    detection_msg_pub_ptr=&detection_msg_pub;
    detection_image_pub_ptr=&detection_image_pub;

    ros::spin();

    return 0;
}