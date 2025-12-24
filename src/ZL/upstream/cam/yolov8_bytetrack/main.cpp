#include "yolov8_lib.h"
#include "BYTETracker.h"

//ROSNODE
#include<ros/ros.h>
#include<cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include<geometry_msgs/PointStamped.h>
#include <quadrotor_msgs/BoundingBox.h>
//
#include <std_msgs/Bool.h>

float scorethreshold=0.80f;
float costthreshold=100.0f;
// std::vector<int>  trackClasses {0, 1, 2, 3, 5, 7};  // person, bicycle, car, motorcycle, bus, truck
std::vector<int>  trackClasses {0};  // person, bicycle, car, motorcycle, bus, truck
ros::Publisher *detection_msg_pub_ptr=nullptr;
ros::Publisher *detection_image_pub_ptr=nullptr;

std::string pad_topic;
std::string pad_topic_pause;
std::string image_topic_sub;
std::string detection_topic_pub;
std::string detection_bbox_pub;

bool pad_mode=false;
bool pad_topic_sub=false;
bool FlagObjFind=false;
bool FrameInitial=false;
int ObjId = 1;
float LastLoatcion[2]={0.0,0.0};
int Frame_loss=0;
int Frame_loss_interval=100;

//YOLOv8 predictor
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

void padTopicSub(const std_msgs::Bool::ConstPtr& padmsg)
{
    if(pad_mode==false)
    return;

    pad_topic_sub=true;
    std::cout<<"Pad Command Received"<<std::endl;
    return;
}

void padTopicPause(const std_msgs::Bool::ConstPtr& padpausemsg)
{
    if(pad_mode == false || pad_topic_sub == false)
    return;

    pad_topic_sub=false;
    std::cout<<"Pad Pause Received"<<std::endl;
    return;
}

void imageCallback(const sensor_msgs::ImageConstPtr& msg)
{
    if(pad_mode==true && pad_topic_sub==false)
    {
     std::cout<<"Wait for Pad Command"<<std::endl;
     return;
    }

    try
    {   
        // std::cout<<"Process detect"<<std::endl;
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        cv::Mat img = cv_ptr->image;


        auto start = std::chrono::system_clock::now();
        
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

        auto end = std::chrono::system_clock::now();
        auto total_ms = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();

        float cost = 0;
        FlagObjFind=false;

        for (size_t i = 0; i < output_stracks.size(); i++)
        {
            //1.当前帧是否跟踪到目标（初始化后第一次检测到的对象设为目标）
            if(FlagObjFind)
            continue;

            std::vector<float> tlwh = output_stracks[i].tlwh;
            bool vertical = tlwh[2] / tlwh[3] > 3.0;
            if(!FrameInitial)
            {
            if (tlwh[2] * tlwh[3] > 20 && !vertical && output_stracks[i].score > scorethreshold)
                {
                cv::Scalar s = tracker.get_color(output_stracks[i].track_id);
                cv::putText(img, cv::format("%d", output_stracks[i].track_id), cv::Point(tlwh[0], tlwh[1] - 5), 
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

            ObjId=output_stracks[i].track_id;
            FrameInitial=true;
            FlagObjFind=true;
            LastLoatcion[0]=(x_min+x_max)/2;
            LastLoatcion[1]=(y_min+y_max)/2;
              }
            }
            else{
             //2.将当前帧目标与跟踪目标id匹配
             if(output_stracks[i].track_id!=ObjId)
                continue;
                if (tlwh[2] * tlwh[3] > 20 && !vertical && output_stracks[i].score > scorethreshold)
                {                
                cv::Scalar s = tracker.get_color(output_stracks[i].track_id);
                cv::putText(img, cv::format("%d", output_stracks[i].track_id), cv::Point(tlwh[0], tlwh[1] - 5), 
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

            FlagObjFind=true;
            LastLoatcion[0]=(x_min+x_max)/2;
            LastLoatcion[1]=(y_min+y_max)/2;
                }
            }
        }

        //ReFind Object
        if(!FlagObjFind && FrameInitial)
        {
            //3.当前帧未匹配到目标，尝试更新跟踪目标（利用像素坐标距离）
            std::cout<<"Object Loss! Try to Update!"<<std::endl;
            std::map<float,STrack> cost_map;
            for (size_t i = 0; i < output_stracks.size(); i++)
            {
                if(FlagObjFind)
                continue;
                std::vector<float> tlwh = output_stracks[i].tlwh;
                bool vertical = tlwh[2] / tlwh[3] > 3.0;
                 if (tlwh[2] * tlwh[3] > 20 && !vertical && output_stracks[i].score > scorethreshold)
                {   
                    int location_x=tlwh[0]+tlwh[2]/2;
                    int location_y=tlwh[1]+tlwh[3]/2;
                    float dis1=pow(location_x-LastLoatcion[0],2);
                    float dis2=pow(location_y-LastLoatcion[1],2);
                    float cost=sqrt(dis1+dis2);


                    if (cost >= 0 && cost <= costthreshold) {
                    cost_map.insert(std::make_pair(cost,output_stracks[i]));
                    }
                }
            }
            //4.利用像素距离更新成功
            if(!cost_map.empty()){
                auto p_cost_map=cost_map.begin();
                std::vector<float> tlwh = p_cost_map->second.tlwh;
                cv::Scalar s = tracker.get_color(p_cost_map->second.track_id);
                cv::putText(img, cv::format("%d", p_cost_map->second.track_id), cv::Point(tlwh[0], tlwh[1] - 5), 
                            0, 0.6, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
                cv::rectangle(img, cv::Rect(tlwh[0], tlwh[1], tlwh[2], tlwh[3]), s, 2);
            int x_min=tlwh[0];
            int y_min=tlwh[1];
            int x_max=tlwh[0]+tlwh[2];
            int y_max=tlwh[1]+tlwh[3];
            quadrotor_msgs::BoundingBox box_msg;
            box_msg.id=p_cost_map->second.track_id;
            box_msg.probability=p_cost_map->second.score;
            box_msg.xmin=x_min;
            box_msg.ymin=y_min;
            box_msg.xmax=x_max;
            box_msg.ymax=y_max;
            
            detection_msg_pub_ptr->publish(box_msg);
            ROS_INFO("X:%.2ld,Y:%.2ld,Z:%.2f,TimeStamp:%d",box_msg.xmin, box_msg.ymin, box_msg.probability,ros::Time::now().sec);

            FlagObjFind = true;
            ObjId=p_cost_map->second.track_id;;
            LastLoatcion[0]=(x_min+x_max)/2;
            LastLoatcion[1]=(y_min+y_max)/2;  
            }
            else{
            //5.更新失败,若丢失帧过多则重置跟踪器
            std::cout<<"Could Not Find Object!"<<std::endl;
            Frame_loss++;
                if(Frame_loss>Frame_loss_interval)
                {
                std::cout<<"Frame Loss! Try to ReFind Object!"<<std::endl;
                Frame_loss=0;
                FrameInitial=false;
                }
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
    ros::NodeHandle nh_private=ros::NodeHandle("~");

    nh_private.getParam("pad_mode",pad_mode);
    nh_private.getParam("pad_topic",pad_topic);
    nh_private.getParam("pad_topic_pause",pad_topic_pause);
    nh_private.getParam("image_topic_sub",image_topic_sub);
    nh_private.getParam("detection_topic_pub",detection_topic_pub);
    nh_private.getParam("detection_bbox_pub",detection_bbox_pub); 
    nh_private.getParam("trtFile_path",trtFile); 
    nh_private.getParam("scorethreshold",scorethreshold); 
    nh_private.getParam("costthreshold",costthreshold);
    nh_private.getParam("Frame_loss_interval",Frame_loss_interval);

    ros::Subscriber sub_topic_pad = nh.subscribe<std_msgs::Bool>(pad_topic, 5, padTopicSub);
    ros::Subscriber sub_topic_pause = nh.subscribe<std_msgs::Bool>(pad_topic_pause, 5, padTopicPause);
    ros::Subscriber sub = nh.subscribe<sensor_msgs::Image>(image_topic_sub, 5, imageCallback);
    ros::Publisher detection_msg_pub=nh.advertise<quadrotor_msgs::BoundingBox>(detection_topic_pub,5);
    ros::Publisher detection_image_pub=nh.advertise<sensor_msgs::Image>(detection_bbox_pub,5);
    detection_msg_pub_ptr=&detection_msg_pub;
    detection_image_pub_ptr=&detection_image_pub;

    ros::spin();

    return 0;
}