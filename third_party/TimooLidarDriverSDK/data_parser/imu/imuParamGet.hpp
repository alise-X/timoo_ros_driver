#pragma once
#include <cmath>
#include <vector>
#include "complementary_filter.hpp"

namespace timoo {
namespace driver {
namespace imu {


class ImuParamGet
{
public:
    struct ZeroParam{double x,y,z;};
    struct ImuResult{
        double q0,q1,q2,q3;
        double x_angle,y_angle,z_angle;
        double x_acc,y_acc,z_acc;
        void init(){q0=q1=q2=q3=0;x_angle=y_angle=z_angle=0;x_acc=y_acc=z_acc=0;}
    };

    ImuResult imu_result_;
    imu_tools::ComplementaryFilter filter_;
    double pre_time_;
    ZeroParam zero_param_;
    std::vector<ZeroParam> zero_buf_;
    int zero_count_;
    int zero_need_count_;
    double rotate_b_[2][2];

    ImuParamGet(double axis_offset=0)
    {
        pre_time_=0;
        zero_param_={0,0,0};
        zero_count_=0;
        zero_need_count_=40;

        double r=axis_offset*M_PI/180.0;
        rotate_b_[0][0]=cos(r);
        rotate_b_[0][1]=-sin(r);
        rotate_b_[1][0]=sin(r);
        rotate_b_[1][1]=cos(r);

        imu_result_.init();
    }

    inline void rotateImu(double &ax,double &ay,double &az,double &gx,double &gy,double &gz)
    {
        double tx=ax,ty=ay,tgx=gx,tgy=gy;
        ax=tx*rotate_b_[0][0]+ty*rotate_b_[1][0];
        ay=tx*rotate_b_[0][1]+ty*rotate_b_[1][1];
        gx=tgx*rotate_b_[0][0]+tgy*rotate_b_[1][0];
        gy=tgx*rotate_b_[0][1]+tgy*rotate_b_[1][1];
    }

    bool imuGet(double gx,double gy,double gz,double ax,double ay,double az,double time,
                bool orientation_enable=true,bool zero_calibrate_enable=true)
    {

        rotateImu(ax,ay,az,gx,gy,gz);

        if(pre_time_==0){pre_time_=time;return false;}

        double dt=time-pre_time_;
        // std::cout << "IMU dt: " << dt << std::endl;
        if(dt<=0)return false;
        pre_time_=time;

        if(zero_calibrate_enable&&zero_buf_.size()<5)
        {
            zero_param_.x+=gx;
            zero_param_.y+=gy;
            zero_param_.z+=gz;
            zero_count_++;

            if(zero_count_%zero_need_count_==0)
            {
                ZeroParam p;
                p.x=zero_param_.x/zero_need_count_;
                p.y=zero_param_.y/zero_need_count_;
                p.z=zero_param_.z/zero_need_count_;
                zero_buf_.push_back(p);
                zero_param_={0,0,0};
            }
            return false;
        }

        if(zero_buf_.size()==5)
        {
            zero_param_={0,0,0};

            for(auto &p:zero_buf_)
            {
                zero_param_.x+=p.x;
                zero_param_.y+=p.y;
                zero_param_.z+=p.z;
            }

            zero_param_.x/=5;
            zero_param_.y/=5;
            zero_param_.z/=5;

            zero_buf_.push_back(zero_param_);
        }

        gx-=zero_param_.x;
        gy-=zero_param_.y;
        gz-=zero_param_.z;

        imu_result_.x_acc=ax;
        imu_result_.y_acc=ay;
        imu_result_.z_acc=az;

        imu_result_.x_angle=gx;
        imu_result_.y_angle=gy;
        imu_result_.z_angle=gz;

        static double q0=1,q1=0,q2=0,q3=0;

        if(orientation_enable)
        {
            filter_.update(ax,ay,az,gx,gy,gz,dt,q0,q1,q2,q3);
            filter_.getOrientation(q0, q1, q2, q3);
        }

        imu_result_.q0=q0;
        imu_result_.q1=q1;
        imu_result_.q2=q2;
        imu_result_.q3=q3;

        return true;
    }
};

} // namespace tm32b
} // namespace driver
} // namespace timoo
