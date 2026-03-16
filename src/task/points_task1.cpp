#include "task/points_task.h"

// 修1: 引入必要的计时头文件 <<<<<<
#include <chrono>
#include <iostream>
#include <iomanip> // 用于控制输出格式

// ================= 新增: 引入导出 PCD 文件所需的头文件 =================
#include <pcl/io/pcd_io.h>
#include <string>
// ====================================================================

namespace wr_scan
{
    // ================= 新增: 定义键盘回调相关的变量与函数 =================
    // 定义一个标志位，用于记录是否按下了保存键
    bool g_save_frame_flag = false;

    // 键盘事件回调函数
    void keyboardEventOccurred(const pcl::visualization::KeyboardEvent &event, void *nothing)
    {
        // 当焦点在 PCL 可视化窗口并按下 's' 或 'S' 键时，触发保存
        if ((event.getKeySym() == "s" || event.getKeySym() == "S") && event.keyDown())
        {
            g_save_frame_flag = true;
            std::cout << "\033[32m[保存] 检测到按键 'S'，准备保存当前帧...\033[0m" << std::endl;
        }
    }
    // ====================================================================

    PointsTask::PointsTask() // 构造函数
    {
        initial();
    }

    PointsTask::~PointsTask() // 析构函数
    {
        close(sock_points_); // 关闭套接字

        free(input_data_cloud_a_); // 释放指针
        free(input_data_cloud_b_); // 释放指针

        delete points_udp_task_; // 释放空间
    }

    bool PointsTask::initial()
    {
        points_udp_task_ = new Udp(1001); // 开辟空间
        sock_points_ = points_udp_task_->getSock();
        server_addr_points_ = points_udp_task_->getServerAddr();
        addr_size_points_ = points_udp_task_->getAddrSize();

        input_data_cloud_a_ = (PointData *)calloc(POINT_DATA_LEN, sizeof(PointData)); // 开辟空间
        input_data_cloud_b_ = (PointData *)calloc(POINT_DATA_LEN, sizeof(PointData));

        // 创建线程
        pthread_mutex_init(&points_listen_mutex_, NULL);
        pthread_mutex_lock(&points_listen_mutex_);
        pthread_create(&points_listen_th_, NULL, &PointsTask::ListenPointsFunc, this);
        pthread_mutex_unlock(&points_listen_mutex_);

        pthread_mutex_init(&points_send_mutex_, NULL);
        pthread_mutex_lock(&points_send_mutex_);
        pthread_create(&points_send_th_, NULL, &PointsTask::sendPointsFunc, this);
        pthread_mutex_unlock(&points_send_mutex_);

        return true;
    }

    void PointsTask::sendPointsData(const char *str_data)
    {
        points_udp_task_->sendDataToServer(str_data);
    }

    void *PointsTask::ListenPointsFunc(void *arg)
    {
        PointsTask *obj = static_cast<PointsTask *>(arg);

        PCLData *recvData = new PCLData();

        bool flag = false;
        int count = 0;

        // >>>>>> 修改处 2: 定义静态变量记录上一次收到完整帧的时间
        static auto last_udp_time = std::chrono::steady_clock::now();
    

        while (1)
        {
            pthread_mutex_lock(&obj->points_listen_mutex_); // 锁定互斥锁
            
            recvfrom(obj->sock_points_, (char *)recvData, sizeof(PCLData), 0, (struct sockaddr *)&obj->server_addr_points_, &obj->addr_size_points_);

            if (recvData->data_type[0] == 0x5A && recvData->data_type[1] == 0xA5) // 帧头
            {
                count++; 

                if (recvData->lable == 0x00) // 开始
                {
                    if (flag) flag = false; else flag = true;
                }

                uint64_t timestamp_data = recvData->timestamp; 
                obj->points_time_sec_ = timestamp_data / (1000 * 1000);  
                obj->points_time_nsec_ = (timestamp_data % 1000) * 1000; 

                for (int i = 0; i < 120; i++)
                {
                    int index = (count - 1) * 120 + i;

                    int row = recvData->row[i]; 
                    int col = recvData->col[i]; 
                   
                    float point_x = (float)recvData->point_x[i] / 1000 * 2; 
                    if (point_x < 0) { double b = 0; double s = 1 / b; point_x = s; }
                    float point_y = (float)recvData->point_y[i] / 1000 * 2; 
                    float point_z = (float)recvData->point_z[i] / 1000 * 2; 
                    int intensity = recvData->intensity[i];

                    PointData cloud_temp;
                    cloud_temp.x = point_x;
                    cloud_temp.y = point_y;
                    cloud_temp.z = point_z;
                    cloud_temp.intensity = intensity;
                    cloud_temp.ring = col / 4;               
                    cloud_temp.time = (float)timestamp_data; 

                    if (flag) obj->input_data_cloud_a_[index] = cloud_temp;
                    else obj->input_data_cloud_b_[index] = cloud_temp;
                }

                if (recvData->lable == 0x02) // 一帧结束
                {
                    count = 0;
                    if (flag) obj->use_a_or_b_ = true; else obj->use_a_or_b_ = false;
                    obj->lable_data_ = recvData->lable;

                    // >>>>>> 修改处 3: 打印 UDP 接收间隔 
                    auto curr_udp_time = std::chrono::steady_clock::now();
                    double udp_gap = std::chrono::duration<double, std::milli>(curr_udp_time - last_udp_time).count();
                    last_udp_time = curr_udp_time;

                    // 只有当间隔异常（比如超过 120ms）才打印警告，避免刷屏
                    if (udp_gap > 120.0) {
                        std::cout << "\033[33m[UDP 警告] 接收间隔过长: " << udp_gap << " ms (正常应为100ms)\033[0m" << std::endl;
                    }
                    
                }
            }

            pthread_mutex_unlock(&obj->points_listen_mutex_); // 解除互斥锁
        }
        delete recvData;

        pthread_mutex_destroy(&obj->points_listen_mutex_); // 销毁互斥锁

        return nullptr;
    }

    void *PointsTask::sendPointsFunc(void *arg)
    {
        PointsTask *obj = static_cast<PointsTask *>(arg);

        pcl::PointCloud<pcl::PointXYZI>::Ptr point_cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>);

        point_cloud_ptr->width = POINT_DATA_LEN;
        point_cloud_ptr->height = 1;
        point_cloud_ptr->points.resize(point_cloud_ptr->width * point_cloud_ptr->height);

        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
        viewer->setBackgroundColor(0, 0, 0); 

        // ================= 新增: 注册键盘回调事件 =================
        viewer->registerKeyboardCallback(keyboardEventOccurred, nullptr);
        // ========================================================

        pcl::visualization::PointCloudColorHandlerGenericField<pcl::PointXYZI> fild_color(point_cloud_ptr, "intensity"); 
        viewer->addPointCloud<pcl::PointXYZI>(point_cloud_ptr, fild_color, "sample cloud");                              

        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "sample cloud"); 
        viewer->addCoordinateSystem(1.0);
        viewer->initCameraParameters();

        while (!viewer->wasStopped())
        {
            pthread_mutex_lock(&obj->points_send_mutex_); // 锁定互斥锁

            if (obj->lable_data_ == 2)
            {
                // >>>>>> 修改处 4: 记录开始处理的时间点 <<<<<<
                auto t_start = std::chrono::steady_clock::now();
                // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

                if (obj->use_a_or_b_)
                {
                    for (size_t i = 0; i < POINT_DATA_LEN; i++)
                    {
                        point_cloud_ptr->points[i].x = obj->input_data_cloud_a_[i].x;
                        point_cloud_ptr->points[i].y = obj->input_data_cloud_a_[i].y;
                        point_cloud_ptr->points[i].z = obj->input_data_cloud_a_[i].z;
                        point_cloud_ptr->points[i].intensity = obj->input_data_cloud_a_[i].intensity;
                    }
                }
                else
                {
                    for (size_t i = 0; i < POINT_DATA_LEN; i++)
                    {
                        point_cloud_ptr->points[i].x = obj->input_data_cloud_b_[i].x;
                        point_cloud_ptr->points[i].y = obj->input_data_cloud_b_[i].y;
                        point_cloud_ptr->points[i].z = obj->input_data_cloud_b_[i].z;
                        point_cloud_ptr->points[i].intensity = obj->input_data_cloud_b_[i].intensity;
                    }
                }
                
                // >>>>>> 修改处 5: 记录数据搬运结束时间 <<<<<<
                auto t_copy_done = std::chrono::steady_clock::now();
                // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

                // 更新点云
                pcl::visualization::PointCloudColorHandlerGenericField<pcl::PointXYZI> fild_color(point_cloud_ptr, "intensity");
                viewer->updatePointCloud<pcl::PointXYZI>(point_cloud_ptr, fild_color, "sample cloud");
                
                // >>>>>> 修改处 6: 记录 updatePointCloud 结束时间 <<<<<<
                auto t_update_done = std::chrono::steady_clock::now();
                // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

                // ================= 新增: 判断是否需要保存当前帧 =================
                if (g_save_frame_flag)
                {
                    static int saved_count = 0; // 记录保存的文件序号
                    std::string filename = "frame_" + std::to_string(saved_count++) + ".pcd";
                    
                    // 使用 Binary 模式保存速度更快，且占用空间小
                    pcl::io::savePCDFileBinary(filename, *point_cloud_ptr);
                    std::cout << "\033[32m[成功] 已将点云保存至文件: " << filename 
                              << " (共 " << point_cloud_ptr->size() << " 个点)\033[0m" << std::endl;
                    
                    g_save_frame_flag = false; // 重置标志位
                }
                // ==============================================================

                // 发布点云
                viewer->spinOnce(1); 

                // >>>>>> 修改处 7: 记录 spinOnce 渲染结束时间并打印分析结果 <<<<<<
                auto t_render_done = std::chrono::steady_clock::now();

                // 计算各阶段耗时 (毫秒)
                double t_copy = std::chrono::duration<double, std::milli>(t_copy_done - t_start).count();
                double t_update = std::chrono::duration<double, std::milli>(t_update_done - t_copy_done).count();
                double t_render = std::chrono::duration<double, std::milli>(t_render_done - t_update_done).count();
                double t_total = std::chrono::duration<double, std::milli>(t_render_done - t_start).count();

                // 打印分析结果
                std::cout << "------------------------------------------------" << std::endl;
                std::cout << "1. Data copy Time Consumption: " << std::fixed << std::setprecision(2) << t_copy << " ms" << std::endl;
                std::cout << "2. Update Time Consumption  : " << t_update << " ms" << std::endl;
                std::cout << "3. Render Time Consumption    : " << t_render << " ms" << std::endl;
                std::cout << ">>> All Time Consumption: " << t_total << " ms (理论FPS: " << (1000.0/t_total) << ")" << std::endl;
                

                obj->lable_data_ = 0;
            }
            else
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1)); // 1毫秒
            }
            pthread_mutex_unlock(&obj->points_send_mutex_); // 解除互斥锁
        }

        pthread_mutex_destroy(&obj->points_send_mutex_); // 销毁互斥锁

        return nullptr;
    }
}