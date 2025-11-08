#include <SPI.h>
#include <Adafruit_PN532.h>
#include <WiFi.h> 
#include <PubSubClient.h> 

// Khai báo wifi
const char* ssid = "Tan Khoa";
const char* password = "0333840008";

// khai báo mqtt
const char* mqtt_server = "broker.hivemq.com";
const int mqtt_port = 1883;
const char* topic_dieu_khien = "robot/lenh"; 

// khởi tạo mqtt
WiFiClient espClient;
PubSubClient client(espClient);

// Dò line
#define CHAN_CAM_BIEN_1 1
#define CHAN_CAM_BIEN_2 2
#define CHAN_CAM_BIEN_3 3
#define CHAN_CAM_BIEN_4 4
#define CHAN_CAM_BIEN_5 5

//Điều khiển động cơ
#define CHAN_AIN1 10
#define CHAN_AIN2 11
#define CHAN_PWMA 12
#define CHAN_BIN1 13
#define CHAN_BIN2 14
#define CHAN_PWMB 15
#define CHAN_STBY 9

// PN532
#define SCK_PIN 18
#define MISO_PIN 19
#define MOSI_PIN 21
#define SS_PIN 17

// Cảm biến chạm
#define CHAN_CAM_BIEN_CHAM 35

// Khai báo pid và dò line
const int tan_so_pwm = 5000;
const int do_phan_giai_pwm = 8;
double he_so_Kp = 30;
double he_so_Ki = 0.8;
double he_so_Kd = 15;
int toc_do_toi_da = 170;
int toc_do_co_ban = 120;
int toc_do_khoi_dong = 200; // Tốc độ ban đầu
const long THOI_GIAN_KHOI_DONG = 200; // Tăng tốc trong 200ms
unsigned long thoi_diem_bat_dau_khoi_dong = 0; // thời điểm bắt đầu từ lúc ra lệnh trên web

float he_so_hieu_chinh_trai = 1.0;
float he_so_hieu_chinh_phai = 1.26;
long sai_so = 0;//error
long sai_so_cuoi = 0;//previous_error
long tich_phan = 0; // I
long dao_ham = 0; // D

enum TT {
  TRANG_THAI_CHO_LENH,      // Robot đang ở vạch xuất phát, chờ lệnh MQTT
  TRANG_THAI_KHOI_DONG,     //  Tăng tốc lúc bắt đầu
  TRANG_THAI_DI,            // Trạng thái đang đi đến bàn phục vụ
  TRANG_THAI_VE,            // Trạng thái đã phục vụ xong về đích
  TRANG_THAI_DUNG_CHO_CHAM  // Trạng thái dừng chỗ bàn phục vụ
};
TT trang_thai_hien_tai = TRANG_THAI_CHO_LENH; // Bắt đầu ở trạng thái chờ

// Biến để robot "nhớ" nó đang đi đến bàn nào
enum Ban {
  BAN_1,
  BAN_2
};
Ban muc_tieu_hien_tai; // Biến này sẽ được gán khi có lệnh MQTT

uint8_t uid_nga_re[] = { 0xBD, 0xB4, 0x80, 0x05 };          // Ngã ba
uint8_t uid_diem_cuoi_ban1[] = { 0xA3, 0xAE, 0x33, 0xAD }; // Đích Bàn 1 
uint8_t uid_diem_cuoi_ban2[] = { 0xD9, 0x66, 0x81, 0x12 }; // Đích Bàn 2
uint8_t uid_diem_xuat_phat[] = { 0x52, 0x96, 0xF1, 0x5C }; // Đích về nhà

const uint8_t uid_length = 4;

SPIClass spi_bus = SPIClass(HSPI);
Adafruit_PN532 nfc(SS_PIN, &spi_bus);
//------------------------------------------------------------------mqtt----------------------------------------------------------
void callback(char* topic, byte* payload, unsigned int length) {
  Serial.print("Nhan duoc lenh tu Web [");
  Serial.print(topic);
  Serial.print("] ");
  
  String message;
  for (int i = 0; i < length; i++) {
    message += (char)payload[i];
  }
  Serial.println(message);

  if (trang_thai_hien_tai == TRANG_THAI_CHO_LENH) {
    bool co_lenh_di = false;
    if (message == "DI_DEN_BAN_1") {
      Serial.println("-> OK! Bat dau di den Ban 1.");
      muc_tieu_hien_tai = BAN_1; 
      co_lenh_di = true;
    }
    else if (message == "DI_DEN_BAN_2") {
      Serial.println("-> OK! Bat dau di den Ban 2.");
      muc_tieu_hien_tai = BAN_2; 
      co_lenh_di = true;
    }
    
    // Logic khởi động khi có lệnh
    if (co_lenh_di) {
      Serial.println("-> Chuyen sang trang thai KHOI DONG (Boost)");
      trang_thai_hien_tai = TRANG_THAI_KHOI_DONG; // Chuyển sang trạng thái khởi động
      thoi_diem_bat_dau_khoi_dong = millis();     // Lưu thời điểm bắt đầu
      // Reset PID
      tich_phan = 0;
      sai_so_cuoi = 0;
      dao_ham = 0;
    }
    else {
      Serial.println("-> Lenh la, khong xu ly.");
    }
  } else {
    Serial.println("-> Robot dang ban, bo qua lenh!");
  }
}

void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Dang ket noi Wi-Fi den ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nDa ket noi Wi-Fi!");
  Serial.print("Dia chi IP: ");
  Serial.println(WiFi.localIP());
}

void reconnect_mqtt() {
  while (!client.connected()) {
    Serial.print("Dang thu ket noi MQTT...");
    String clientId = "ESP32-Robot-";
    clientId += String(random(0xffff), HEX);
    if (client.connect(clientId.c_str())) {
      Serial.println("\n--- KET NOI MQTT THANH CONG! ---");
      client.subscribe(topic_dieu_khien);
      Serial.print("Da dang ky nhan lenh tu topic: ");
      Serial.println(topic_dieu_khien);
    } else {
      Serial.print("That bai, ma loi = ");
      Serial.print(client.state());
      Serial.println("... Thu lai sau 5 giay");
      delay(5000);
    }
  }
}
//------------------------------------------------------------------setup----------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.println("--- BAT DAU KHOI TAO HE THONG ---");

  // --- động cơ ---
  Serial.println("Khoi tao chan dieu khien dong co...");
  pinMode(CHAN_STBY, OUTPUT);
  pinMode(CHAN_AIN1, OUTPUT);
  pinMode(CHAN_AIN2, OUTPUT);
  pinMode(CHAN_BIN1, OUTPUT);
  pinMode(CHAN_BIN2, OUTPUT);
  ledcAttach(CHAN_PWMA, tan_so_pwm, do_phan_giai_pwm);
  ledcAttach(CHAN_PWMB, tan_so_pwm, do_phan_giai_pwm);
  digitalWrite(CHAN_STBY, HIGH);
  Serial.println("Khoi tao dong co thanh cong!");

  // --- dò line ---
  Serial.println("Khoi tao 5 cam bien do line (Digital)...");
  pinMode(CHAN_CAM_BIEN_1, INPUT);
  pinMode(CHAN_CAM_BIEN_2, INPUT);
  pinMode(CHAN_CAM_BIEN_3, INPUT);
  pinMode(CHAN_CAM_BIEN_4, INPUT);
  pinMode(CHAN_CAM_BIEN_5, INPUT);
  Serial.println("Khoi tao cam bien do line thanh cong!");

  //Cảm biến chạm
  Serial.println("Khoi tao cam bien cham...");
  pinMode(CHAN_CAM_BIEN_CHAM, INPUT);
  Serial.println("Khoi tao cam bien cham thanh cong!");

  //rfid
  Serial.println("Khoi tao dau doc RFID (PN532)...");
  spi_bus.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SS_PIN);
  nfc.begin();
  uint32_t versiondata = nfc.getFirmwareVersion();
  if (!versiondata) {
    Serial.print("Khong tim thay module PN532!");
    while (1) delay(10);
  }
  Serial.print("Tim thay chip PN5"); Serial.println((versiondata >> 24) & 0xFF, HEX);
  Serial.print("Firmware ver. "); Serial.print((versiondata >> 16) & 0xFF, DEC);
  Serial.print('.'); Serial.println((versiondata >> 8) & 0xFF, DEC);
  nfc.SAMConfig();
  nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
  
  Serial.println("Khoi tao RFID thanh cong.");

  // khởi tạo wifi và mqtt
  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback); 

  //kết thúc
  Serial.println("\n*** KHOI TAO THANH CONG. ROBOT BAT DAU CHAY! ***");
  Serial.println("TRANG THAI HIEN TAI: CHO LENH TU MQTT");
  dieu_khien_dong_co(0, 0); // Đảm bảo robot đứng yên khi chờ
}
//------------------------------------------------------------------Các hàm điều khiển động cơ,pid,rfid----------------------------------------------------------
// Ham so sanh hai mang UID
bool so_sanh_uid(uint8_t* uid_da_doc, uint8_t length_da_doc, uint8_t* uid_muc_tieu, uint8_t length_muc_tieu) {
  if (length_da_doc != length_muc_tieu) {
      return false;
  }
  for (uint8_t i = 0; i < length_da_doc; i++) {
    if (uid_da_doc[i] != uid_muc_tieu[i]) {
      return false;
    }
  }
  return true;
}

// hàm đọc cảm biến tính toán sai số
void doc_cam_bien() {
  bool s[5];
  
  // Giả định: 1 là VẠCH TRẮNG, 0 là VẠCH ĐEN
  s[0] = digitalRead(CHAN_CAM_BIEN_1);
  s[1] = digitalRead(CHAN_CAM_BIEN_2);
  s[2] = digitalRead(CHAN_CAM_BIEN_3);
  s[3] = digitalRead(CHAN_CAM_BIEN_4);
  s[4] = digitalRead(CHAN_CAM_BIEN_5); 
  
  if (s[0] == 1 && s[1] == 1 && s[2] == 1 && s[3] == 1 && s[4] == 0) { sai_so = 4; }
  else if (s[0] == 1 && s[1] == 1 && s[2] == 1 && s[3] == 0 && s[4] == 0) { sai_so = 3; }
  else if (s[0] == 1 && s[1] == 1 && s[2] == 1 && s[3] == 0 && s[4] == 1) { sai_so = 2; }
  else if (s[0] == 1 && s[1] == 1 && s[2] == 0 && s[3] == 0 && s[4] == 1) { sai_so = 1; }
  else if (s[0] == 1 && s[1] == 1 && s[2] == 0 && s[3] == 1 && s[4] == 1) { sai_so = 0; }
  else if (s[0] == 1 && s[1] == 0 && s[2] == 0 && s[3] == 1 && s[4] == 1) { sai_so = -1; }
  else if (s[0] == 1 && s[1] == 0 && s[2] == 1 && s[3] == 1 && s[4] == 1) { sai_so = -2; }
  else if (s[0] == 0 && s[1] == 0 && s[2] == 1 && s[3] == 1 && s[4] == 1) { sai_so = -3; }
  else if (s[0] == 0 && s[1] == 1 && s[2] == 1 && s[3] == 1 && s[4] == 1) { sai_so = -4; }
  else if (s[0] == 1 && s[1] == 1 && s[2] == 1 && s[3] == 1 && s[4] == 1) { sai_so = sai_so_cuoi; }
  else if (s[0] == 0 && s[1] == 0 && s[2] == 0 && s[3] == 0 && s[4] == 0) { sai_so = 0; }
  else { sai_so = sai_so_cuoi; }
}

void dieu_khien_dong_co(int toc_do_trai, int toc_do_phai) {
    
  float toc_do_trai_hieu_chinh = (float)toc_do_trai * he_so_hieu_chinh_trai;
  float toc_do_phai_hieu_chinh = (float)toc_do_phai * he_so_hieu_chinh_phai;
  
  int toc_do_toi_da_trai_moi = min((int)(toc_do_toi_da * he_so_hieu_chinh_trai), 255);
  toc_do_trai = constrain((int)toc_do_trai_hieu_chinh, -toc_do_toi_da_trai_moi, toc_do_toi_da_trai_moi);
  int toc_do_toi_da_phai_moi = min((int)(toc_do_toi_da * he_so_hieu_chinh_phai), 255);
  toc_do_phai = constrain((int)toc_do_phai_hieu_chinh, -toc_do_toi_da_phai_moi, toc_do_toi_da_phai_moi);

  if (toc_do_trai > 0) {
    digitalWrite(CHAN_AIN1, HIGH);
    digitalWrite(CHAN_AIN2, LOW);
  } else {
    digitalWrite(CHAN_AIN1, LOW);
    digitalWrite(CHAN_AIN2, HIGH);
  }
  ledcWrite(CHAN_PWMA, abs(toc_do_trai));
  
  if (toc_do_phai > 0) {
    digitalWrite(CHAN_BIN1, HIGH);
    digitalWrite(CHAN_BIN2, LOW);
  } else {
    digitalWrite(CHAN_BIN1, LOW);
    digitalWrite(CHAN_BIN2, HIGH);
  }
  ledcWrite(CHAN_PWMB, abs(toc_do_phai));
}

void thuc_hien_re_phai() {
  Serial.println("--- Bat dau re phai ---");
  int toc_do_re = 120;
  dieu_khien_dong_co(toc_do_re, -toc_do_re);
  Serial.println("Giai doan 1: Roi khoi vach hien tai...");
  
  while (digitalRead(CHAN_CAM_BIEN_3) == 0) { 
    dieu_khien_dong_co(toc_do_re, -toc_do_re);
    delay(5);
  }
  Serial.println("...Da roi khoi vach. Dang tren nen trang.");
  Serial.println("Giai doan 2: Tim vach tiep theo...");
  while (digitalRead(CHAN_CAM_BIEN_3) == 1) { 
    dieu_khien_dong_co(toc_do_re, -toc_do_re);
    delay(5);
  }

  Serial.println("--- Da tim thay vach moi! ---");
  dieu_khien_dong_co(toc_do_co_ban, toc_do_co_ban);
  delay(150);
  tich_phan = 0;
  dao_ham = 0;
  sai_so_cuoi = 0;
  nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
}

void thuc_hien_re_trai() {
  int toc_do_re = 120;
  dieu_khien_dong_co(-toc_do_re, toc_do_re);
  Serial.println("Giai doan 1: Roi khoi vach hien tai...");
  
  while (digitalRead(CHAN_CAM_BIEN_3) == 0) { 
    dieu_khien_dong_co(-toc_do_re, toc_do_re);
    delay(5);
  }
  Serial.println("...Da roi khoi vach. Dang tren nen trang.");
  Serial.println("Giai doan 2: Tim vach tiep theo...");
  while (digitalRead(CHAN_CAM_BIEN_3) == 1) { 
    dieu_khien_dong_co(-toc_do_re, toc_do_re);
    delay(5);
  }
  dieu_khien_dong_co(toc_do_co_ban, toc_do_co_ban);
  delay(150);
  tich_phan = 0;
  dao_ham = 0;
  sai_so_cuoi = 0;
  nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
}

void thuc_hien_quay_dau_180() {
  Serial.println("--- Bat dau quay ---");
  int toc_do_re = 100;
  dieu_khien_dong_co(toc_do_re, -toc_do_re);
  Serial.println("Giai doan 1: Roi khoi vach hien tai...");
  
  while (digitalRead(CHAN_CAM_BIEN_3) == 0) { 
    dieu_khien_dong_co(toc_do_re, -toc_do_re);
    delay(5);
  }
  Serial.println("...Da roi khoi vach. Dang tren nen trang.");
  Serial.println("Giai doan 2: Tim vach de quay ve...");
  while (digitalRead(CHAN_CAM_BIEN_3) == 1) { 
    dieu_khien_dong_co(toc_do_re, -toc_do_re);
    delay(5);
  }
  Serial.println("--- Da tim thay vach! Hoan tat quay dau! ---");
  dieu_khien_dong_co(toc_do_co_ban, toc_do_co_ban);
  delay(150);
  tich_phan = 0;
  dao_ham = 0;
  sai_so_cuoi = 0;
  trang_thai_hien_tai = TRANG_THAI_VE; 
  Serial.println("!!! DA CHUYEN SANG TRANG THAI: LUOT VE !!!");
  nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
}

void thuc_hien_quay_dau_180_dich() {
  int toc_do_re = 100;
  dieu_khien_dong_co(toc_do_re, -toc_do_re);
  
  while (digitalRead(CHAN_CAM_BIEN_5) == 1) { 
    dieu_khien_dong_co(toc_do_re, -toc_do_re);
    delay(5);
  }
  delay(150);
  tich_phan = 0;
  dao_ham = 0;
  sai_so_cuoi = 0;
  nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
}
//------------------------------------------------------------------loop----------------------------------------------------------
void loop() {

  // kiểm tra kết nối
  if (!client.connected()) {
    reconnect_mqtt(); // Nếu mất kết nối, kết nối lại
  }
  client.loop(); // Xử lý các tin nhắn MQTT đến

  // xét trạng thái của robot
  switch (trang_thai_hien_tai) {

    // TH1: đứng yên chờ lệnh
    case TRANG_THAI_CHO_LENH:
      break; 

    // TH2: trạng thái khởi động
    case TRANG_THAI_KHOI_DONG:
    { 
      doc_cam_bien();
      tich_phan += sai_so;
      dao_ham = sai_so - sai_so_cuoi;
      long gia_tri_dieu_chinh_khoi_dong = (he_so_Kp * sai_so) + (he_so_Ki * tich_phan) + (he_so_Kd * dao_ham);
      
      // Sử dụng toc_do_khoi_dong thay vì toc_do_co_ban
      int toc_do_trai = toc_do_khoi_dong + gia_tri_dieu_chinh_khoi_dong;
      int toc_do_phai = toc_do_khoi_dong - gia_tri_dieu_chinh_khoi_dong;
      dieu_khien_dong_co(toc_do_trai, toc_do_phai);
      sai_so_cuoi = sai_so;

      // Kiểm tra xem đã hết thời gian tăng tốc chưa
      if (millis() - thoi_diem_bat_dau_khoi_dong > THOI_GIAN_KHOI_DONG) {
          Serial.println("-> Het qua trinh khoi dong. Chuyen sang toc do do line co ban.");
          trang_thai_hien_tai = TRANG_THAI_DI; // Chuyển sang trạng thái đi bình thường
      }
      delay(10);
    } 
      break;

    // TH3: Đứng chờ chạm
    case TRANG_THAI_DUNG_CHO_CHAM:
      if (digitalRead(CHAN_CAM_BIEN_CHAM) == HIGH) { //đọc cảm biến chạm phát hiện chạm
        Serial.println("CAM BIEN DA CHAM! Thuc hien QUAY DAU 180 do.");
        thuc_hien_quay_dau_180(); // Hàm này sẽ tự chuyển state -> TRANG_THAI_VE
      } else {
        // chưa chạm thì đứng yên
      }
      break; // Thoát switch

    // TH4: Đi hoặc về
    case TRANG_THAI_DI:
    case TRANG_THAI_VE:
    {
      uint8_t success;
      uint8_t uid[] = { 0, 0, 0, 0, 0, 0, 0 };
      uint8_t uidLength;
      
      success = nfc.readDetectedPassiveTargetID(uid, &uidLength);

      // nếu có thẻ
      if (success) {
        // In UID của thẻ
        Serial.print("Phat hien the! UID: ");
        String uid_str = "";
        for (uint8_t i = 0; i < uidLength; i++) {
          if (uid[i] < 0x10) uid_str += " 0";
          else uid_str += " ";
          uid_str += String(uid[i], HEX);
        }
        uid_str.toUpperCase();
        uid_str.trim();
        Serial.println(uid_str);

        // 1. Nếu là thẻ NGÃ RẼ (BD B4 80 05)
        if (so_sanh_uid(uid, uidLength, uid_nga_re, uid_length)) {
          
          if (trang_thai_hien_tai == TRANG_THAI_DI) {
            if (muc_tieu_hien_tai == BAN_1) {
              Serial.println("Trang thai: DI (den Ban 1). Phat hien NGA RE. Thuc hien RE PHAI.");
              thuc_hien_re_phai();
            } else { // (muc_tieu_hien_tai == BAN_2)
              Serial.println("Trang thai: DI (den Ban 2). Phat hien NGA RE. Thuc hien RE TRAI.");
              thuc_hien_re_trai();
            }
          } 
          else { 
              Serial.println("Trang thai: VE. Phat hien the NGA RE. Kiem tra dich den...");
              if (muc_tieu_hien_tai == BAN_1) {
                  Serial.println("-> Dang ve tu BAN 1. Thuc hien RE TRAI.");
                  thuc_hien_re_trai();
              } else { 
                  Serial.println("-> Dang ve tu BAN 2. Thuc hien RE PHAI.");
                  thuc_hien_re_phai(); 
              }
            }
        }
        
        // 2. Nếu là thẻ ĐÍCH BÀN 1 (A3 AE 33 AD) 
        else if (so_sanh_uid(uid, uidLength, uid_diem_cuoi_ban1, uid_length)) {
          Serial.println("Phat hien the DIEM CUOI (BAN 1 - A3 AE 33 AD). DUNG LAI va cho cham...");
          dieu_khien_dong_co(0, 0);
          trang_thai_hien_tai = TRANG_THAI_DUNG_CHO_CHAM; 
          nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
        }

        // 3. Nếu là thẻ ĐÍCH BÀN 2 (D9 66 81 12)
        else if (so_sanh_uid(uid, uidLength, uid_diem_cuoi_ban2, uid_length)) {
          Serial.println("Phat hien the DIEM CUOI (BAN 2 - D9 66 81 12). DUNG LAI va cho cham...");
          dieu_khien_dong_co(0, 0);
          trang_thai_hien_tai = TRANG_THAI_DUNG_CHO_CHAM; 
          nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
        }

        // 4. Nếu là thẻ ĐÍCH VỀ (52 96 F1 5C)
        else if (so_sanh_uid(uid, uidLength, uid_diem_xuat_phat, uid_length)) {
          if (trang_thai_hien_tai == TRANG_THAI_VE) {
            Serial.println("Phat hien DICH VE (52 96 F1 5C). Da ve den nha. CHO LENH MOI.");
            thuc_hien_quay_dau_180_dich(); // Dùng hàm quay 180 
            dieu_khien_dong_co(0, 0); 
            trang_thai_hien_tai = TRANG_THAI_CHO_LENH; 
            nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
          } else {
             Serial.println("Phat hien DICH VE (nhung dang di). Bo qua.");
             nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
          }
        }
        // 5. Nếu là thẻ lạ
        else {
          Serial.println("Phat hien the la. Bo qua.");
          nfc.startPassiveTargetIDDetection(PN532_MIFARE_ISO14443A);
        }
      
      // ko có thẻ thì tiếp tục dò line 
      } else {
        doc_cam_bien();
        tich_phan += sai_so;
        dao_ham = sai_so - sai_so_cuoi;
        long gia_tri_dieu_chinh = (he_so_Kp * sai_so) + (he_so_Ki * tich_phan) + (he_so_Kd * dao_ham);
        // Sử dụng toc_do_co_ban
        int toc_do_trai = toc_do_co_ban + gia_tri_dieu_chinh;
        int toc_do_phai = toc_do_co_ban - gia_tri_dieu_chinh;
        dieu_khien_dong_co(toc_do_trai, toc_do_phai);
        sai_so_cuoi = sai_so;
        delay(10); // Delay cua PID
      }
    } 
      break;   
  } 
}