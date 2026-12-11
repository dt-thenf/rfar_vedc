# rfar_vedc

## Cấu hình mạng cho Helmet

1. Sao chép `Helmet/NetworkConfig.example.h` thành `Helmet/NetworkConfig.local.h`.
2. Điền `WiFiSsid` và `WiFiPassword`. Để gửi MQTT, điền `MqttHost`, `MqttPort` và `MqttTopic`. Để gửi HTTPS, điền `HttpsUrlPrefix` với URL đầy đủ đến vị trí nhận JSON đã mã hóa, bao gồm phần tham số đứng trước JSON nếu máy chủ yêu cầu.
3. Biên dịch và nạp `Helmet/Helmet.ino` trên máy có tệp cấu hình riêng.

Firmware có thể biên dịch với cấu hình mẫu để chạy cảm biến và BLE mà không gửi dữ liệu mạng. Có thể bật MQTT và HTTPS độc lập sau khi cấu hình Wi-Fi.

Git bỏ qua `Helmet/NetworkConfig.local.h`. Tệp firmware đã biên dịch với cấu hình riêng có thể chứa các giá trị này. Giữ cả cấu hình riêng và bản firmware tương ứng ngoài bản phát hành công khai.
