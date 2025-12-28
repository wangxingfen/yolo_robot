#include <Arduino.h>

#include "esp_camera.h"
#include <base64.h>

#define CAMERA_MODEL_XIAO_ESP32S3 // Has PSRAM
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 10
#define SIOD_GPIO_NUM 40
#define SIOC_GPIO_NUM 39

#define Y9_GPIO_NUM 48
#define Y8_GPIO_NUM 11
#define Y7_GPIO_NUM 12
#define Y6_GPIO_NUM 14
#define Y5_GPIO_NUM 16
#define Y4_GPIO_NUM 18
#define Y3_GPIO_NUM 17
#define Y2_GPIO_NUM 15
#define VSYNC_GPIO_NUM 38
#define HREF_GPIO_NUM 47
#define PCLK_GPIO_NUM 13

#define LED_GPIO_NUM 21

unsigned long lastCaptureTime = 0; // 上次捕获时间

String image_base64()
{
  // 拍照
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb)
  {
    Serial.println("Failed to get camera frame buffer");
    return "error";
  }
  else
  {
    // 将fb->buf转为base64字符串
    String image = base64::encode(fb->buf, fb->len);
    Serial.println("image_base64 success");
    // 释放图像缓冲区
    esp_camera_fb_return(fb);
    return image;
  }
}

void setup()
{
  Serial.begin(115200);
  while (!Serial)
    ; // 当串口监视器打开时，程序开始执行

  Serial.println("Starting Camera");

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.frame_size = FRAMESIZE_SVGA; // 降低分辨率以提高传输速度
  config.pixel_format = PIXFORMAT_JPEG; // 用于流媒体
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 8; // 提高图像质量
  config.fb_count = 2; // 使用双缓冲以提高帧率

  // 如果存在PSRAM，使用UXGA分辨率和更高的JPEG质量
  if (config.pixel_format == PIXFORMAT_JPEG)
  {
    if (psramFound())
    {
      config.jpeg_quality = 10;
      config.fb_count = 2;
    }
    else
    {
      // 当PSRAM不可用时，限制帧大小
      config.frame_size = FRAMESIZE_SVGA;
      config.fb_location = CAMERA_FB_IN_DRAM;
    }
  }

  // 初始化摄像头
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK)
  {
    Serial.printf("Camera init failed with error 0x%x", err);
    return;
  }
  Serial.println("Camera Ready");
}

void loop()
{
  // 检查串口是否有数据
  if (Serial.available())
  {
    if (Serial.read() == '1')
    {
      // 获取当前时间
      unsigned long now = millis();

      // 如果距离上次拍照已超过150毫秒，则拍照
      if ((now - lastCaptureTime) >= 150)
      {
        String image = image_base64();
        if (image != "error")
        {
          // 将图像base64编码发送回Python
          String jsonResponse = R"({"image":")" + image + R"("})";
          Serial.println(jsonResponse);
          Serial.flush(); // 确保数据立即发送
        }
        else
        {
          // 发送错误信息
          Serial.println(R"({"image":"error"})");
          Serial.flush();
        }
        lastCaptureTime = now;
      }
    }
  }
}