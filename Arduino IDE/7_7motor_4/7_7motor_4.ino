#include <Dynamixel2Arduino.h>

// Harap sesuaikan dengan perangkat keras Anda.
#define DXL_SERIAL Serial1
#define DEBUG_SERIAL Serial
const int DXL_DIR_PIN = 28;

// --- Konfigurasi Motor ---
const uint8_t BROADCAST_ID = 254;
const float DYNAMIXEL_PROTOCOL_VERSION = 1.0;
const uint8_t DXL_ID_CNT = 7;
// Urutan ID: [0] [1]  [2]  [3]  [4] [5] [6]
const uint8_t DXL_ID_LIST[DXL_ID_CNT] = { 7, 10,  3,  11,  8,  4,  1 };

// --- Definisi Alamat Control Table (untuk AX-12) ---
#define CW_ANGLE_LIMIT_ADDR 6
#define CCW_ANGLE_LIMIT_ADDR 8
#define TORQUE_ENABLE_ADDR 24
#define LED_ADDR 25
#define PRESENT_POSITION_ADDR 36
#define CW_COMPLIANCE_MARGIN_ADDR 26
#define CCW_COMPLIANCE_MARGIN_ADDR 27
#define CW_COMPLIANCE_SLOPE_ADDR 28
#define CCW_COMPLIANCE_SLOPE_ADDR 29
#define GOAL_POSITION_ADDR 30 
#define MOVING_SPEED_ADDR 32
const uint16_t SW_START_ADDR = GOAL_POSITION_ADDR; // Alamat untuk SyncWrite

// --- Struktur Data untuk SyncWrite ---
typedef struct sw_data {
  int32_t goal_position;
} __attribute__((packed)) sw_data_t;

sw_data_t sw_data[DXL_ID_CNT];
DYNAMIXEL::InfoSyncWriteInst_t sw_infos;
DYNAMIXEL::XELInfoSyncWrite_t info_xels_sw[DXL_ID_CNT];

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem; // Namespace untuk nama item control table

// --- Variabel Global untuk Parameter Tuning ---
String command_buffer = "";
uint16_t speed_ = 45;
uint16_t cw_limit = 0;
uint16_t ccw_limit = 1023;
static uint8_t power_fail_counter = 0; // Penghitung untuk deteksi daya motor mati

// Parameter spesifik untuk setiap motor
uint8_t cw_margin_std = 2;
uint8_t ccw_margin_std = 2;
uint8_t cw_slope_std = 16;
uint8_t ccw_slope_std = 16;

uint8_t cw_margin_j1 = 1;
uint8_t ccw_margin_j1 = 1;
uint8_t cw_slope_j1 = 16;
uint8_t ccw_slope_j1 = 16;

void configureMotorParameters(); // Deklarasi fungsi

static bool motors_are_presumed_off = false; 

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  DEBUG_SERIAL.begin(115200);
  while(!DEBUG_SERIAL);
  
  dxl.begin(115200);
  dxl.setPortProtocolVersion(DYNAMIXEL_PROTOCOL_VERSION);

  // Panggil fungsi untuk mengatur parameter permanen (EEPROM) motor.
  configureMotorParameters();

  // --- Menyiapkan struktur SyncWrite untuk "motor 2" (ID 10 & 3) ---
  sw_infos.packet.p_buf = nullptr;
  sw_infos.addr = SW_START_ADDR;
  sw_infos.addr_length = 2; // Panjang data Goal Position adalah 2 byte
  sw_infos.p_xels = info_xels_sw;
  sw_infos.xel_count = 2;
  info_xels_sw[0].id = DXL_ID_LIST[1]; // ID 10
  info_xels_sw[0].p_data = (uint8_t*)&sw_data[0].goal_position;
  info_xels_sw[1].id = DXL_ID_LIST[2]; // ID 3
  info_xels_sw[1].p_data = (uint8_t*)&sw_data[1].goal_position;

  // Memberikan instruksi kepada pengguna
  DEBUG_SERIAL.println("\n===== Sistem Kontrol Robot Siap =====");
  DEBUG_SERIAL.println("Format Perintah:");
  DEBUG_SERIAL.println(" - motor 1 : <pos> (Kontrol ID 7)");
  DEBUG_SERIAL.println(" - motor 2 : <pos> (Kontrol sinkron ID 10 & 3)");
  DEBUG_SERIAL.println(" - ... (dan seterusnya untuk motor 3, 4, 5, 6)");
  DEBUG_SERIAL.println(" - all : p1,p2,p3,p4,p5,p6");
  DEBUG_SERIAL.println(" - t (Torque Off), z (Torque On)");
  DEBUG_SERIAL.println(" - config (Jalankan ulang konfigurasi parameter motor)");
  DEBUG_SERIAL.println("======================================\n");
  
  // Aktifkan torsi untuk semua motor setelah setup selesai
  dxl.torqueOn(BROADCAST_ID);
}

void loop() {
  while (DEBUG_SERIAL.available()) {
    char inChar = (char)DEBUG_SERIAL.read();
    if (inChar == '\n') {
      processCommand(command_buffer);
      command_buffer = "";
    } else {
      command_buffer += inChar;
    }
  }
  static unsigned long lastCheckTime = 0;
  // Periksa status motor setiap 1 detik
  if (millis() - lastCheckTime > 500) {
    checkMotorStatus();
    lastCheckTime = millis();
  }
}

void processCommand(String command) {
  command.trim();
  if (command.length() == 0) return;

  bool is_movement_command = false;

  if (command.equalsIgnoreCase("t")) {
    dxl.torqueOff(BROADCAST_ID);
    dxl.ledOn(BROADCAST_ID);
    DEBUG_SERIAL.println("[CMD] Torsi semua motor: OFF");
  } else if (command.equalsIgnoreCase("z")) {
    dxl.torqueOn(BROADCAST_ID);
    dxl.ledOff(BROADCAST_ID);
    DEBUG_SERIAL.println("[CMD] Torsi semua motor: ON");
  } else if (command.equalsIgnoreCase("config")) {
    configureMotorParameters();
    dxl.torqueOn(BROADCAST_ID);
    DEBUG_SERIAL.println("[CMD] Konfigurasi parameter motor telah dijalankan ulang.");
  } else if (command.startsWith("motor 1 : ")) {
    uint16_t pos = command.substring(10).toInt();
    dxl.setGoalPosition(DXL_ID_LIST[0], pos);
    DEBUG_SERIAL.print("[CMD] Motor 1 (ID 7) -> Posisi: "); DEBUG_SERIAL.println(pos);
    is_movement_command = true;
  } else if (command.startsWith("motor 2 : ")) {
    uint16_t pos1 = command.substring(10).toInt();
    if (pos1 >= 0 && pos1 <= 1023) {
      sw_data[0].goal_position = pos1;
      sw_data[1].goal_position = 1023 - pos1;
      if (dxl.syncWrite(&sw_infos)) {
        DEBUG_SERIAL.print("[SyncWrite] Motor 2 -> ID 10: ");
        DEBUG_SERIAL.print(sw_data[0].goal_position);
        DEBUG_SERIAL.print(", ID 3: ");
        DEBUG_SERIAL.println(sw_data[1].goal_position);
      } else {
        DEBUG_SERIAL.print("[SyncWrite] Gagal, Kode Error: ");
        DEBUG_SERIAL.println(dxl.getLastLibErrCode());
      }
    } else {
       DEBUG_SERIAL.println("Error: Posisi harus antara 0 dan 1023.");
    }
    is_movement_command = true;
  } else if (command.startsWith("motor 3 : ")) {
    uint16_t pos = command.substring(10).toInt();
    dxl.setGoalPosition(DXL_ID_LIST[3], pos);
    DEBUG_SERIAL.print("[CMD] Motor 3 (ID 11) -> Posisi: "); DEBUG_SERIAL.println(pos);
    is_movement_command = true;
  } else if (command.startsWith("motor 4 : ")) {
    uint16_t pos = command.substring(10).toInt();
    dxl.setGoalPosition(DXL_ID_LIST[4], pos);
    DEBUG_SERIAL.print("[CMD] Motor 4 (ID 8) -> Posisi: "); DEBUG_SERIAL.println(pos);
    is_movement_command = true;
  } else if (command.startsWith("motor 5 : ")) {
    uint16_t pos = command.substring(10).toInt();
    dxl.setGoalPosition(DXL_ID_LIST[5], pos);
    DEBUG_SERIAL.print("[CMD] Motor 5 (ID 4) -> Posisi: "); DEBUG_SERIAL.println(pos);
    is_movement_command = true;
  } else if (command.startsWith("motor 6 : ")) {
    uint16_t pos = command.substring(10).toInt();
    dxl.setGoalPosition(DXL_ID_LIST[6], pos);
    DEBUG_SERIAL.print("[CMD] Motor 6 (ID 1) -> Posisi: "); DEBUG_SERIAL.println(pos);
    is_movement_command = true;
  } else if (command.startsWith("all : ")) {
    String positions_str = command.substring(6);
    uint16_t target_pos[6];
    int part_count = 0;
    String temp_str = "";
    for(int i = 0; i < positions_str.length(); i++){
      char c = positions_str.charAt(i);
      if(c == ',') {
        if(part_count < 6) target_pos[part_count++] = temp_str.toInt();
        temp_str = "";
      } else {
        temp_str += c;
      }
    }
    if(part_count < 6) target_pos[part_count++] = temp_str.toInt();
    
    if(part_count == 6){
      DEBUG_SERIAL.println("[CMD] Menggerakkan semua motor.");
      dxl.setGoalPosition(DXL_ID_LIST[0], target_pos[0]);
      dxl.setGoalPosition(DXL_ID_LIST[3], target_pos[2]);
      dxl.setGoalPosition(DXL_ID_LIST[4], target_pos[3]);
      dxl.setGoalPosition(DXL_ID_LIST[5], target_pos[4]);
      dxl.setGoalPosition(DXL_ID_LIST[6], target_pos[5]);
      sw_data[0].goal_position = target_pos[1];
      sw_data[1].goal_position = 1024 - target_pos[1];
      dxl.syncWrite(&sw_infos);
    } else {
      DEBUG_SERIAL.print("Error: Jumlah posisi untuk 'all' tidak sesuai. Diterima ");
      DEBUG_SERIAL.print(part_count);
      DEBUG_SERIAL.println(", diharapkan 6.");
    }
    is_movement_command = true;
  } else {
    DEBUG_SERIAL.print("Perintah tidak dikenali: ");
    DEBUG_SERIAL.println(command);
  }

  if (is_movement_command) {
    dxl.torqueOn(BROADCAST_ID);
    dxl.ledOff(BROADCAST_ID);
    power_fail_counter = 0; // Reset penghitung setiap ada gerakan
  }
}

// Fungsi ini mengatur parameter EEPROM. Jalankan hanya saat konfigurasi.
void configureMotorParameters() {
  DEBUG_SERIAL.println("Mengonfigurasi parameter motor (penulisan ke EEPROM)...");
  
  dxl.torqueOff(BROADCAST_ID);

  uint8_t id1 = DXL_ID_LIST[0];
  dxl.write(id1, CW_COMPLIANCE_MARGIN_ADDR, &cw_margin_j1, 1);
  dxl.write(id1, CCW_COMPLIANCE_MARGIN_ADDR, &ccw_margin_j1, 1);
  dxl.write(id1, CW_COMPLIANCE_SLOPE_ADDR, &cw_slope_j1, 1);
  dxl.write(id1, CCW_COMPLIANCE_SLOPE_ADDR, &ccw_slope_j1, 1);
  
  uint8_t id2_a = DXL_ID_LIST[1];
  uint8_t id2_b = DXL_ID_LIST[2];
  dxl.write(id2_a, CW_COMPLIANCE_MARGIN_ADDR, &cw_margin_std, 1);
  dxl.write(id2_a, CCW_COMPLIANCE_MARGIN_ADDR, &ccw_margin_std, 1);
  dxl.write(id2_a, CW_COMPLIANCE_SLOPE_ADDR, &cw_slope_std, 1);
  dxl.write(id2_a, CCW_COMPLIANCE_SLOPE_ADDR, &cw_slope_std, 1);
  dxl.write(id2_b, CW_COMPLIANCE_MARGIN_ADDR, &cw_margin_std, 1);
  dxl.write(id2_b, CCW_COMPLIANCE_MARGIN_ADDR, &ccw_margin_std, 1);
  dxl.write(id2_b, CW_COMPLIANCE_SLOPE_ADDR, &cw_slope_std, 1);
  dxl.write(id2_b, CCW_COMPLIANCE_SLOPE_ADDR, &ccw_slope_std, 1);

  for(int i = 3; i < DXL_ID_CNT; i++) {
    uint8_t current_id = DXL_ID_LIST[i];
    dxl.write(current_id, CW_COMPLIANCE_MARGIN_ADDR, &cw_margin_std, 1);
    dxl.write(current_id, CCW_COMPLIANCE_MARGIN_ADDR, &ccw_margin_std, 1);
    dxl.write(current_id, CW_COMPLIANCE_SLOPE_ADDR, &cw_slope_std, 1);
    dxl.write(current_id, CCW_COMPLIANCE_SLOPE_ADDR, &cw_slope_std, 1);
  }
  
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    uint8_t current_id = DXL_ID_LIST[i];
    dxl.write(current_id, CW_ANGLE_LIMIT_ADDR, (uint8_t*)&cw_limit, 2);
    dxl.write(current_id, CCW_ANGLE_LIMIT_ADDR, (uint8_t*)&ccw_limit, 2);
    dxl.setOperatingMode(current_id, OP_POSITION);
    dxl.write(current_id, MOVING_SPEED_ADDR, (uint8_t*)&speed_, 2);
  }
  
  DEBUG_SERIAL.println("Konfigurasi selesai.");
}

void checkMotorStatus() {
  bool at_least_one_motor_is_active = false;
  String position_string = "pos : "; // String untuk membangun format output

  // Langkah 1: Baca posisi semua motor, bangun string output, dan cek status aktif
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    int32_t current_pos = dxl.getPresentPosition(DXL_ID_LIST[i]);

    // Jika posisi valid (bukan error) dan bukan 0, anggap motor aktif
    if (current_pos > 0) {
      at_least_one_motor_is_active = true;
    }

    // Bangun string output, KECUALIKAN ID 3 (yang ada di index 2)
    if (i != 2) { 
      position_string += String(current_pos);
      // Tambahkan koma untuk semua kecuali yang terakhir (motor ke-6, yaitu index 6)
      if (i < DXL_ID_CNT - 1) {
        position_string += ",";
      }
    }
  }

  // Tampilkan string posisi yang sudah diformat ke Serial Monitor
  DEBUG_SERIAL.println(position_string);

  // Langkah 2: Jalankan logika State Machine untuk rekonfigurasi otomatis
  if (motors_are_presumed_off && at_least_one_motor_is_active) {
    // KONDISI TRIGGER: Sistem tadinya dianggap mati, sekarang hidup lagi!
    DEBUG_SERIAL.println("=========================================================");
    DEBUG_SERIAL.println("DAYA MOTOR TERDETEKSI KEMBALI! MENJALANKAN ULANG KONFIGURASI...");
    DEBUG_SERIAL.println("=========================================================");
    configureMotorParameters();
    dxl.torqueOn(BROADCAST_ID); // Pastikan torsi ON kembali
    power_fail_counter = 0;     // Reset penghitung
    motors_are_presumed_off = false; // Kembali ke state normal
  
  } else if (!at_least_one_motor_is_active) {
    // KONDISI MENUNGGU: Tidak ada motor yang aktif, mulai/lanjutkan hitungan.
    power_fail_counter++;
    DEBUG_SERIAL.print("Tidak ada motor aktif terdeteksi. Penghitung: ");
    DEBUG_SERIAL.println(power_fail_counter);

    // Jika hitungan sudah mencapai 5 DAN kita belum di state "mati"
    if (power_fail_counter >= 3 && !motors_are_presumed_off) {
      DEBUG_SERIAL.println("---------------------------------------------------------");
      DEBUG_SERIAL.println("Daya motor diduga mati. Masuk mode menunggu re-aktivasi...");
      DEBUG_SERIAL.println("---------------------------------------------------------");
      motors_are_presumed_off = true; // Set state "mati"
    }
  } else {
    // KONDISI NORMAL: Sistem hidup dan berjalan seperti biasa.
    if(power_fail_counter > 0){
        DEBUG_SERIAL.println("Motor aktif, sistem normal. Men-reset penghitung.");
    }
    power_fail_counter = 0;
    motors_are_presumed_off = false;
  }
}