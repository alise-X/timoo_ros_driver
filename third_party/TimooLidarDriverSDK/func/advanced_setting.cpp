#include "advanced_setting.h"



namespace timoo {
namespace driver {

AdvancedSetting :: AdvancedSetting(int port ){

    port_ = port;
}

AdvancedSetting::~AdvancedSetting(){}

bool AdvancedSetting::checkpacket(const std::vector<u_char>& data)
{
    if((data[962]!=first_packet_buf_[962]) && (data[963]!=first_packet_buf_[963]))
    {
        return false;
    }

    for(int i = 834 ;i < 898 ;i ++)
    {
        if(data[i] != first_packet_buf_[i])
        {
            return false;
        }
    }

    return true;
}

void AdvancedSetting::updateBuffer(const std::vector<u_char>& data){
    // 加锁保护 buf_ 更新
    std::lock_guard<std::mutex> lock(buf_mutex_);

    buf_ = data;

    //std::cout << "recv buf_" << std::endl;
    if(first_packet_buf_.empty())
    {
        first_packet_buf_ = data;
        PrintfSerialNumber();
    }
}

bool AdvancedSetting::setDormant(){

    if(buf_.empty()){return false;}


   if(!checkpacket(buf_))
    {
        SendFirstPacket();
        std::cout << "error buf_" << std::endl;
        return false;
    }

    unsigned char UCWP_buff[1206];

    // 帧头识别符：0xAA, 0x00, 0xFF, 0x11, 0x22, 0x22, 0xAA, 0xAA
    UCWP_buff[0] = 0xAA;
    UCWP_buff[1] = 0x00;
    UCWP_buff[2] = 0xFF;
    UCWP_buff[3] = 0x11;
    UCWP_buff[4] = 0x22;
    UCWP_buff[5] = 0x22;
    UCWP_buff[6] = 0xAA;
    UCWP_buff[7] = 0xAA;

    // 拷贝buf_内容（加锁保护）
    {
    std::lock_guard<std::mutex> lock(buf_mutex_);

        for (int i = 8; i < 46; ++i) {
            UCWP_buff[i] = buf_[i];
        }

        UCWP_buff[46] = 0x00;
        UCWP_buff[47] = 0x01;

        for (int i = 48; i < 1204; ++i) {
            UCWP_buff[i] = buf_[i];
        }
    }

    // 帧尾
    UCWP_buff[1204] = 0x0F;
    UCWP_buff[1205] = 0xF0;

    std::string ip_addr_ = std::to_string(UCWP_buff[10]) + "." +
                           std::to_string(UCWP_buff[11]) + "." + 
                           std::to_string(UCWP_buff[12]) + "." + 
                           std::to_string(UCWP_buff[13]);

    //std::cout << ip_addr_ <<"    " <<   port_ <<" sleep!!!!" <<std::endl;

    int g_socketudp = socket(2,2,0);
    sockaddr_in toaddr;
    toaddr.sin_family = AF_INET;
    toaddr.sin_port = htons(port_);
    toaddr.sin_addr.s_addr = inet_addr(ip_addr_.c_str());
    
    size_t  len = sendto(g_socketudp, (void *)UCWP_buff, 1206, 0, (struct sockaddr *)&toaddr, sizeof(toaddr));
    close(g_socketudp);
    return true;
}

bool AdvancedSetting::setWakeUp(){
    if(buf_.empty()){return false;}


   if(!checkpacket(buf_))
    {
        std::cout << "error buf_" << std::endl;
        SendFirstPacket();
        return false;
    }

    unsigned char UCWP_buff[1206];

    // 帧头识别符：0xAA, 0x00, 0xFF, 0x11, 0x22, 0x22, 0xAA, 0xAA
    UCWP_buff[0] = 0xAA;
    UCWP_buff[1] = 0x00;
    UCWP_buff[2] = 0xFF;
    UCWP_buff[3] = 0x11;
    UCWP_buff[4] = 0x22;
    UCWP_buff[5] = 0x22;
    UCWP_buff[6] = 0xAA;
    UCWP_buff[7] = 0xAA;

    // 拷贝buf_内容（加锁保护）
    {
        std::lock_guard<std::mutex> lock(buf_mutex_);
        for (int i = 8; i < 46; ++i) {
            UCWP_buff[i] = buf_[i];
        }

        UCWP_buff[46] = 0x00;
        UCWP_buff[47] = 0x00;

        for (int i = 48; i < 1204; ++i) {
            UCWP_buff[i] = buf_[i];
        }
    }
    // 帧尾
    UCWP_buff[1204] = 0x0F;
    UCWP_buff[1205] = 0xF0;

    std::string ip_addr_ = std::to_string(UCWP_buff[10]) + "." +
                           std::to_string(UCWP_buff[11]) + "." + 
                           std::to_string(UCWP_buff[12]) + "." + 
                           std::to_string(UCWP_buff[13]);

    //  std::cout << ip_addr_ <<"    " <<   port_ <<" wake up!!!!" <<std::endl;


    int g_socketudp = socket(2,2,0);
    sockaddr_in toaddr;
    toaddr.sin_family = AF_INET;
    toaddr.sin_port = htons(port_);
    toaddr.sin_addr.s_addr = inet_addr(ip_addr_.c_str());
    
    size_t  len = sendto(g_socketudp, (void *)UCWP_buff, 1206, 0, (struct sockaddr *)&toaddr, sizeof(toaddr));
    close(g_socketudp);

    return true;

}


// 0 关闭选波功能，使用默认回波模式；0.5M内最强波，0.5M后第一回波
// 1 第一回波
// 2 最强波
// 3 最后波
bool AdvancedSetting::setEchoMode(int echoMode){
    if(buf_.empty()){return false;}


   if(!checkpacket(buf_))
    {
        std::cout << "error buf_" << std::endl;
        SendFirstPacket();
        return false;
    }

    unsigned char UCWP_buff[1206];

    // 帧头识别符：0xAA, 0x00, 0xFF, 0x11, 0x22, 0x22, 0xAA, 0xAA
    UCWP_buff[0] = 0xAA;
    UCWP_buff[1] = 0x00;
    UCWP_buff[2] = 0xFF;
    UCWP_buff[3] = 0x11;
    UCWP_buff[4] = 0x22;
    UCWP_buff[5] = 0x22;
    UCWP_buff[6] = 0xAA;
    UCWP_buff[7] = 0xAA;

    // 拷贝buf_内容（加锁保护）
    {
        std::lock_guard<std::mutex> lock(buf_mutex_);
        for (int i = 8; i < 323; ++i) {
            UCWP_buff[i] = buf_[i];
        }

        switch(echoMode){
          case 0:
          {
            UCWP_buff[323] = 0x00;
            UCWP_buff[324] = 0x00;
            break;
          }
          case 1:
          {
            UCWP_buff[323] = 0xAC;
            UCWP_buff[324] = 0x00;
            break;
          }
          case 2:
          {
            UCWP_buff[323] = 0xAC;
            UCWP_buff[324] = 0x01;
            break;
          }
          case 3:
          {
            UCWP_buff[323] = 0xAC;
            UCWP_buff[324] = 0x02;
            break;
          }
	  default:
	    return false;
        }

        for (int i = 325; i < 1204; ++i) {
            UCWP_buff[i] = buf_[i];
        }
    }
    // 帧尾
    UCWP_buff[1204] = 0x0F;
    UCWP_buff[1205] = 0xF0;

    std::string ip_addr_ = std::to_string(UCWP_buff[10]) + "." +
                           std::to_string(UCWP_buff[11]) + "." +
                           std::to_string(UCWP_buff[12]) + "." +
                           std::to_string(UCWP_buff[13]);


    int g_socketudp = socket(2,2,0);
    sockaddr_in toaddr;
    toaddr.sin_family = AF_INET;
    toaddr.sin_port = htons(port_);
    toaddr.sin_addr.s_addr = inet_addr(ip_addr_.c_str());
    size_t  len = sendto(g_socketudp, (void *)UCWP_buff, 1206, 0, (struct sockaddr *)&toaddr, sizeof(toaddr));
    close(g_socketudp);

    return true;

}



bool AdvancedSetting::SendFirstPacket()
{
    if(buf_.empty()){return false;}

    unsigned char UCWP_buff[1206];

    // 帧头识别符：0xAA, 0x00, 0xFF, 0x11, 0x22, 0x22, 0xAA, 0xAA
    UCWP_buff[0] = 0xAA;
    UCWP_buff[1] = 0x00;
    UCWP_buff[2] = 0xFF;
    UCWP_buff[3] = 0x11;
    UCWP_buff[4] = 0x22;
    UCWP_buff[5] = 0x22;
    UCWP_buff[6] = 0xAA;
    UCWP_buff[7] = 0xAA;

    // 拷贝buf_内容（加锁保护）
    {
        // std::lock_guard<std::mutex> lock(buf_mutex_);
        for (int i = 8; i < 1204; ++i) {
            UCWP_buff[i] = first_packet_buf_[i];
        }
    }
    // 帧尾
    UCWP_buff[1204] = 0x0F;
    UCWP_buff[1205] = 0xF0;

    std::string ip_addr_ = std::to_string(UCWP_buff[10]) + "." +
                           std::to_string(UCWP_buff[11]) + "." + 
                           std::to_string(UCWP_buff[12]) + "." + 
                           std::to_string(UCWP_buff[13]);

    std::cout << ip_addr_ <<"    " <<   port_ <<std::endl;

    int g_socketudp = socket(2,2,0);
    sockaddr_in toaddr;
    toaddr.sin_family = AF_INET;
    toaddr.sin_port = htons(port_);
    toaddr.sin_addr.s_addr = inet_addr(ip_addr_.c_str());
    
    size_t  len = sendto(g_socketudp, (void *)UCWP_buff, 1206, 0, (struct sockaddr *)&toaddr, sizeof(toaddr));
    close(g_socketudp);

    return true;

}

void AdvancedSetting::getStatus() const{


}

std::string AdvancedSetting::PrintfSerialNumber()
{
    if(buf_.empty()){return "";}

      std::string serialNum;

      uint8_t serial_buf[6];
      for(int i = 0; i< 6;i++){
        serial_buf[i] = buf_[48 + i];
      }
      std::cout <<  "1" << std::endl;
      TM_SERIAL_NUMBER * serial_number = (TM_SERIAL_NUMBER*)serial_buf;
      if (serial_number->LIDAR_TYPE == 0x01){
        serialNum.append("16201");

        if (serial_number->LIDAR_VERSION == 0x01){
          serialNum.append("A");
        }
        if (serial_number->LIDAR_VERSION == 0x02){
          serialNum.append("B");
        }
        if (serial_number->LIDAR_VERSION == 0x03){
          serialNum.append("C");
        }

        serialNum.append(std::to_string(serial_number->GET_YEAR));

        if (serial_number->GET_MONTH < 10){
          serialNum.append(std::to_string(serial_number->GET_YEAR));
        }
        else if (serial_number->GET_MONTH == 0x0a){
          serialNum.append("J");
        }
        else if (serial_number->GET_MONTH == 0x0b){
          serialNum.append("Q");
        }
        else if (serial_number->GET_MONTH == 0x0c){
          serialNum.append("K");
        }
        if (serial_number->NUMBER < 10)
          serialNum.append("00");
        else if (serial_number->NUMBER < 100)
          serialNum.append("0");

        serialNum.append(std::to_string(serial_number->NUMBER));
      }
      else if (serial_number->LIDAR_TYPE == 0x02){
        serialNum.append("TM");
        if(buf_.size() > 60){
          std::string str(reinterpret_cast<const char*>(buf_.data() + 56), 2);
          if(str == "01"){
            serialNum.append("S1");
          }
          else if(str == "16"){
            serialNum.append("16");
          }
          else if(str == "32"){
            serialNum.append("32");
          }

        }

        if ((serial_number->LIDAR_VERSION >> 6) == 0x01)
          serialNum.append("S");
        else if ((serial_number->LIDAR_VERSION >> 6 & 0x03) == 0x02)
          serialNum.append("M");
        else if ((serial_number->LIDAR_VERSION >> 6 & 0x03) == 0x03)
          serialNum.append("L");

        if ((serial_number->LIDAR_VERSION  >> 4 & 0x03) == 0x01)
          serialNum.append("N");
        else if ((serial_number->LIDAR_VERSION  >> 4 & 0x03) == 0x02)
          serialNum.append("I");

        uint8_t version_num = serial_number->LIDAR_VERSION & 0x0f;

        std::string v_num = std::to_string(version_num); //2jinzhi
        for (int i = v_num.size(); i < 3; i++)
          serialNum.append("0");
        
        
        serialNum.append(v_num);
        

        serialNum.append(std::to_string(serial_number->GET_YEAR));
        
        if (serial_number->GET_MONTH < 10){
          serialNum.append(std::to_string(serial_number->GET_MONTH));
        }
        else if (serial_number->GET_MONTH == 0x0a){
          serialNum.append("J");
        }
        else if (serial_number->GET_MONTH == 0x0b){
          serialNum.append("Q");
        }
        else if (serial_number->GET_MONTH == 0x0c){
          serialNum.append("K");
        }

        if (serial_number->NUMBER < 10)
          serialNum.append("00");
        else if (serial_number->NUMBER < 100)
          serialNum.append("0");

        serialNum.append(std::to_string(serial_number->NUMBER));
      }

    std::cout << "********************************************************* " << std::endl;
    std::cout << "***************"<<serialNum <<"***************************"<< std::endl;
    std::cout << "********************************************************* " << std::endl;
    return serialNum;

}


} // namespace driver
} // namespace timoo




