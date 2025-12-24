#include "Detection_node.h"

YOLOv8Detector::YOLOv8Detector(ros::NodeHandle& nh){
    nhPrivate.getParam("costthreshold",costthreshold);
    nhPrivate.getParam("scorethreshold",scorethreshold);
    nhPrivate.getParam("confThreshold",confThreshold);
    nhPrivate.getParam("iouThreshold",iouThreshold);
    nhPrivate.getParam("maskThreshold",maskThreshold);
    nhPrivate.getParam("modelPath",modelPath);
    nhPrivate.getParam("input_width",input_width);
    nhPrivate.getParam("input_height",input_height);
    nhPrivate.getParam("imshow",imshow);
    nhPrivate.getParam("detection_msg_topic",detection_msg_topic);
    nhPrivate.getParam("detection_image_topic",detection_image_topic);
    nhPrivate.getParam("input_image_topic",input_image_topic);

    detection_msg_pub=nh.advertise<quadrotor_msgs::BoundingBox>(detection_msg_topic,5);
    detection_image_pub=nh.advertise<sensor_msgs::Image>(detection_image_topic,5);

    sub=nh.subscribe<sensor_msgs::Image>(input_image_topic,5, &YOLOv8Detector::Yolov8Detection,this);//this必要的

    predictor=YoloDetecter(modelPath);
    std::cout << "Model was initialized." << std::endl;

    BYTETracker bytetracker(fps,30);

    input_image= cv::Mat::zeros(input_width,input_height, CV_8UC3);

};

bool YOLOv8Detector::isTrackingClass(int class_id){
	for (auto& c : trackClasses){
		if (class_id == c) return true;
	}
	return false;
}


void YOLOv8Detector::Yolov8Detection(const sensor_msgs::ImageConstPtr &input_image_ros){
    cv_bridge::CvImagePtr cv_ptr_color = cv_bridge::toCvCopy(input_image_ros,sensor_msgs::image_encodings::TYPE_8UC3);//8UC3
    // cv_ptr_color->image.copyTo(input_image);
    
    cv::cvtColor(cv_ptr_color->image,input_image,CV_RGB2BGR);
    int total_ms=0;
    auto start = std::chrono::system_clock::now();
    
     try{
            results = predictor.inference(input_image);
        }
        catch(const std::exception& e){
        std::cerr << e.what() << std::endl;
        }
        std::cout << "22222" << std::endl;

    bytetrack_run();
    
    auto end = std::chrono::system_clock::now();
    total_ms = total_ms + std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();

    if(imshow)
    {
    sensor_msgs::ImagePtr msg = cv_bridge::CvImage(std_msgs::Header(), "bgr8",input_image).toImageMsg();
    detection_image_pub.publish(*msg);
    }

    results.clear();
    results.shrink_to_fit();
}

void YOLOv8Detector::bytetrack_run() {
    std::vector<Object> objects;

    for (long unsigned int j = 0; j < results.size(); j++)
    {
        cv::Rect r = results[j].tlwh;
        float conf = (float)results[j].conf;
        int class_id = (int)results[j].class_id;

        if (isTrackingClass(class_id)){
        cv::Rect_<float> rect((float)r.x, (float)r.y, (float)r.width, (float)r.height);
        Object obj {rect, class_id, conf};
        objects.push_back(obj);
        }
    }

    std::vector<STrack> output_stracks = bytetracker.update(objects);

     for (int i = 0; i < output_stracks.size(); i++)
		{
			std::vector<float> tlwh = output_stracks[i].tlwh;
			// bool vertical = tlwh[2] / tlwh[3] > 1.6;
			// if (tlwh[2] * tlwh[3] > 20 && !vertical)
			if (tlwh[2] * tlwh[3] > 20)
			{
				cv::Scalar s = bytetracker.get_color(output_stracks[i].track_id);
				cv::putText(input_image, cv::format("%d", output_stracks[i].track_id), cv::Point(tlwh[0], tlwh[1] - 5), 
                        0, 0.6, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
                cv::rectangle(input_image, cv::Rect(tlwh[0], tlwh[1], tlwh[2], tlwh[3]), s, 2);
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
            
            detection_msg_pub.publish(box_msg);
            ROS_INFO("X:%.2ld,Y:%.2ld,Z:%.2f,TimeStamp:%d",box_msg.xmin, box_msg.ymin, box_msg.probability,ros::Time::now().sec);

			}
		}
}
