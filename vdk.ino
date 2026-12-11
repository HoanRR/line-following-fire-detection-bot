// =====================================================================
//  XE DO LINE (dong co + bam line giu nhu ban on dinh 03/12) + BLUETOOTH
// =====================================================================
//  1. CAU HINH        chan cam + thong so co dinh + gia tri mac dinh
//  2. KIEU DU LIEU    trang thai, thong so chinh duoc (Tune)
//  4. DONG CO         tang toc mem, day khoi dong, phanh, xoay nhip, he so banh trai
//  5. CAM BIEN        do line
//  7. BAM LINE        theo co huong, re gat, tim line
//  8. THONG SO BAM LINE (EEPROM)
//  9. LENH SERIAL
// 10. SETUP / LOOP
//
//  Serial 115200, go lenh + Enter:
//   g = chay | x = dung | ne = xem thong so | ten=so (vd turn=500) = doi | save = luu | reset = mac dinh
//   a / al = thu ne vat PHAI / TRAI | q = bat/tat in trang thai | u = sieu am | l = mat line
//   e = xoa dem encoder
//   test = kiem tra phan cung (2 dong co + encoder, sieu am, line, bluetooth)
//   test l / test r / test u / test line / test bt = chi test 1 muc
//  Ne vat: av e90 e90l ep10 as ap ax (xem lenh ne)
//  Bat nguon: xe dung yen cho lenh. Gui g qua Bluetooth (hoac USB) de chay, x de dung.
//  Bluetooth: TXD module -> D6, RXD module <- D5, 9600 baud. Lenh giong Serial.
// =====================================================================
#include <Arduino.h>
#include <EEPROM.h>
#include <Servo.h>

// =====================================================================
//  1. CAU HINH (doi o day thi phai nap lai code)
// =====================================================================
// ---------------- Chan ----------------
const byte IN1 = 2, IN2 = 3, ENA = 10;  // banh TRAI  (OUT1/OUT2)
const byte IN3 = 4, IN4 = 7, ENB = 11;  // banh PHAI  (OUT3/OUT4)
const byte BT_TX_PIN = 5;               // RXD module <- D5 (xe gui)
const byte BT_RX_PIN = 6;               // TXD module -> D6 (xe nhan lenh, PD6 / PCINT22)
const byte ENC_L_PIN = 13;              // encoder banh TRAI (PB5 / PCINT5)
const byte ENC_R_PIN = 12;              // encoder banh PHAI (PB4 / PCINT4)
const byte TRIG_PIN = 9;                // sieu am Trig
const byte ECHO_PIN = A1;               // sieu am Echo (chan analog dung nhu chan so)
const byte SERVO_PIN = 8;               // servo quay sieu am

// Do line: thu tu TRAI -> PHAI (OUT1 o ben trai xe). Giu mat A1 tat theo cau hinh xe.
const byte LINE_PINS[5] = {A1, A2, A3, A4, A5};
const bool LINE_USE[5] = {false, true, true, true, true};
const float LINE_POS[5] = {-2, -1, 0, 1, 2};   // am = trai, duong = phai
const byte LINE_ACTIVE_DEFAULT = LOW;          // tren vach den = LOW (khi tu nhan that bai)

// ---------------- Dong co (nhu ban on dinh) ----------------
const bool LEFT_REVERSED = true;        // banh quay LUI khi le ra tien -> doi
const bool RIGHT_REVERSED = true;
const int MAX_PWM = 255;                // gioi han luc that moi banh
const int MIN_RUN_PWM = 70;             // thap nhat banh van quay khi dang chay
const int SPEED_LIMIT = 255;            // gioi han moi banh khi chay toi
const int RAMP_UP = 5;                  // moi 10ms tang toi da 5 -> tang toc em
const int RAMP_DOWN = 10;               // moi 10ms giam toi da 10
const int KICK_PWM = 160;               // day manh khi bat dau chay / xoay (thang ma sat tinh)
const unsigned long KICK_MS = 120;
const int SOFT_KICK_PWM = 100;          // day nhe khi chay lai ngay sau phanh ngan
const unsigned long SOFT_KICK_MS = 50;
const unsigned long BRAKE_MS = 60;      // phanh truoc / sau moi lan xoay -> dut khoat

// XOAY NHIP (re gat / tim line): xoay ROT_PULSE_ON_MS voi luc >= ROT_PULSE_PWM roi PHANH ROT_PULSE_OFF_MS
// -> moi nhip xoay 1 goc nho, cam bien kip doc, khong quet qua line.
// Xoay khong noi -> tang ROT_PULSE_PWM / ROT_PULSE_ON_MS. Van vuot line -> giam ROT_PULSE_ON_MS, tang ROT_PULSE_OFF_MS
const bool ROT_PULSE_MODE = true;
const unsigned long ROT_PULSE_ON_MS = 50;
const unsigned long ROT_PULSE_OFF_MS = 40;
const int ROT_PULSE_PWM = 170;

// ---------------- Bam line (nhu ban on dinh) ----------------
const float CENTER_BAND = 0.8;          // |sai so| nho hon -> di thang; lon hon -> re
const int ARC_INNER_PWM = 70;           // banh trong khi re (0 = dung han)
const float PID_SPIN_R = 1.5;          // che do PID: |sai so| >= muc nay moi xoay tai cho (ca 2 ben).
                                        // Mat A1 tat -> ben trai toi da -1 -> trai chi xoay khi MAT line, con lai PID be mem
const float TURN_ERR = 0.5;             // |sai so| >= muc nay -> xoay tai cho
const float TURN_EXIT = 0.4;            // line ve giua -> thoi xoay
const int ROT_PWM = 130;                // luc xoay khi line con xa
const int ROT_SLOW_PWM = 95;            // luc xoay khi line sap toi giua -> khong vuot qua
const unsigned long ROT_STUCK_MS = 80;  // cam bien dung yen khi xoay -> tang dan luc
const int ROT_BOOST_STEP = 5;
const int ROT_BOOST_MAX = 120;
const unsigned long LOOP_MS = 10;       // chu ky dieu khien

// ---------------- Sieu am + servo ----------------
const unsigned long US_PERIOD_MS = 40;  // do sieu am moi 40ms khi dang bam line
const int SERVO_CENTER = 90, SERVO_LEFT = 160, SERVO_RIGHT = 20;   // servo quay nguoc -> doi LEFT/RIGHT
const unsigned long SERVO_STEP_MS = 15; // moi buoc 2 do sau chung nay ms (lon = quay cham)

// ---------------- Mat line ----------------
const unsigned long GAP_MS = 500;          // line lot khe: di tiep chung nay
const unsigned long TURN_LOST_MS = 1500;   // xoay ma khong thay line chung nay -> ngo qua lai
const unsigned long SWEEP_MS = 600;        // ngo lan 1 dai chung nay, moi lan sau dai them
const byte SWEEP_COUNT = 4;
const unsigned long ALL_LINE_MS = 2000;    // tat ca mat bao line qua lau -> dung


// ---------------- Gia tri MAC DINH cua thong so chinh duoc (lenh "reset" tra ve cac so nay) ----------------
const int DEF_BASE = 85;         // toc do di thang khi bam line
const int DEF_ARC = 85;          // banh ngoai khi re
const int DEF_RIGHT_SCALE = 100;   // he so banh PHAI (%)
const int DEF_PID = 0;         // 1 = bam line bang PID mem, 0 = kieu thang / re / xoay roi rac
const int DEF_KP = 100;         // he so ti le (sai so +-0.5 -> chenh 50 giua 2 banh)
const int DEF_KD = 60;          // he so vi phan (chong lac)
const int DEF_DIST = 20;        // cm: vat can gan hon -> dung lai, quay servo
const int DEF_SPIN_L = 70;      // he so banh TRAI khi XOAY TAI CHO (%)
const int DEF_SPIN_R = 100;     // he so banh PHAI khi XOAY TAI CHO (%)
const int DEF_LEFT_TURN = 100;    // he so banh TRAI khi re / xoay (%). Re PHAI yeu -> tang
const int DEF_RIGHT_TURN = 100;   // he so banh PHAI khi re / xoay (%). Re TRAI gat qua -> giam
const int DEF_LEFT_SCALE = 75;  // he so banh TRAI (%). Xe lech PHAI -> giam, lech TRAI -> tang
// NE VAT CAN bang encoder (vat 10x10cm nam tren doan thang)
const int DEF_AV = 0;           // 1 = ne vat, 0 = dung cho vat duoc lay ra
const int DEF_E90 = 16;         // so xung encoder (trung binh 2 banh) de XOAY TAI CHO 90 do sang PHAI
const int DEF_E90L = 14;       // so xung encoder de XOAY TAI CHO 90 do sang TRAI
const int DEF_EP10 = 10;        // so xung encoder khi xe di thang 10cm
const int DEF_AV_SIDE = 25;     // cm: di ngang ra khoi line
const int DEF_AV_PASS = 40;     // cm: di doc SAU KHI toi ngang vat (vat 10cm + than xe ~20 + du)
const int DEF_AV_AXLE = 8;      // cm: tu hang mat line toi truc banh (cat line xong di them chung nay roi xoay)

// ---------------- Ne vat (co dinh) ----------------
const int AV_DRIVE_PWM = 120;            // luc di thang khi ne (doc lap voi base bam line; bam line cham, ne can du luc de 2 banh deu quay)
const unsigned long AV_BRAKE_MS = 120;  // phanh cuoi moi doan (dai hon BRAKE_MS) -> xe dung han, it troi
const int AV_SPIN_PWM = 170;             // luc xoay tai cho khi ne
const unsigned long AV_SETTLE_MS = 200;  // nghi giua 2 doan (phanh + dung han) truoc khi do encoder doan moi
const int AV_KS = 15;                    // giu thang bang encoder: chenh 1 xung -> chenh 15 PWM
const int AV_KS_MAX = 40;

// ---------------- Tu can 2 banh bang encoder (khi bam line di thang) ----------------
// Line nam giua (chi mat A3 thay) -> 2 banh le ra quay bang nhau. Cu 500ms so xung 2 banh:
//   trai nhieu hon -> tang bal (bot trai, them phai); phai nhieu hon -> giam bal.
const int DEF_SPD = 5;                   // xung/100ms moi banh khi di thang o toc do base (do tu ENC khi xe chay on dinh)
const byte FLAME_PIN = A0;                 // cam bien lua, tin hieu analog
const int DEF_FLAME = 350;               // A0 duoi muc nay -> co lua (lenh fire=). Doi nguoc neu cam bien cua ban TANG khi co lua
const int FLAME_HYST = 40;               // phai len cao hon nguong + muc nay moi het bao
const int DEF_AB = 0;                    // 1 = bat tu can
const int BAL_MAX = 40;                  // gioi han |bal| (%)
const int BAL_STEP_MAX = 3;              // moi lan chinh toi da 3%
const byte BAL_WINDOW = 10;              // so mau 100ms hop le moi lan so sanh (= 1s)
const int BAL_DEADBAND = 3;              // chenh duoi 3% -> coi nhu can
const unsigned long BAL_SETTLE_MS = 300; // vua doi trang thai (xoay xong...) -> cho on dinh moi do
const unsigned long BAL_SAVE_MS = 3000;  // bal dung yen chung nay -> tu luu EEPROM (khong can lenh save)
// =====================================================================
//  2. KIEU DU LIEU + BIEN DUNG CHUNG
// =====================================================================
void tuneSave();
void stopNow();
enum State { ST_STOP, ST_FOLLOW, ST_TURN, ST_SEARCH, ST_OBSTACLE, ST_AVOID };
enum Move { MV_STRAIGHT, MV_LEFT, MV_RIGHT };
struct LineBuf { char buf[24]; byte len; unsigned long lastAt; bool fromBt; };   // gom ky tu thanh lenh (USB / Bluetooth)
// Thong so chinh duoc qua Serial (luu EEPROM bang lenh "save")
struct Tune {
  uint16_t magic;
  int16_t base, arc, leftScale;                       // bam line
  int16_t rightScale;                               // Dung lai o avOn cu (0 hoac 1)
  int16_t leftTurn, rightTurn;                      // he so 2 banh khi RE / XOAY (rieng voi khi di thang)
  int16_t spinL, spinR;                              // he so 2 banh khi XOAY TAI CHO (2 banh nguoc chieu)
  int16_t dist;                                      // cm: vat can gan hon -> dung lai
  int16_t pid, kp, kd;                               // PID mem: pid=1 bat, kp, kd
  int16_t av, e90, ep10, avSide, avPass, avAxle;     // ne vat bang encoder
  int16_t avMagic;                                   // = AV_MAGIC khi cac so ne vat da tung duoc luu
  int16_t e90L;                                      // xung xoay 90 do sang TRAI (e90 = sang PHAI)
  int16_t bal, ab, balMagic;                         // tu can 2 banh bang encoder: bal = % bot banh TRAI / them banh PHAI
  int16_t btBaud;                                    // chi so toc do Bluetooth trong BT_BAUDS (0 = 9600)
  int16_t spd;                                       // xung encoder / 100ms moi banh khi di o toc do base (0 = tat dieu toc)
  int16_t flame;                                     // nguong cam bien lua A0 (analog GIAM khi co lua): A0 < flame -> bao lua
  int16_t reserved[2];                               // Giu tuong thich EEPROM cu (tong van 16 o)

};
Tune T;                       // thong so chinh duoc (phan 8)
State state = ST_STOP;
unsigned long stateSince = 0;
Move moveFlag = MV_STRAIGHT;
byte curMask = 0, latchMask = 0;
byte lineActive = LINE_ACTIVE_DEFAULT;
float lastErr = 0;
int lastSide = 1;             // -1 = line lan cuoi lech TRAI, 1 = PHAI
int curL = 0, curR = 0;
static int pwmL = 0, pwmR = 0;
bool logOn = true;

// =====================================================================
//  BLUETOOTH 9600 (gui D5, nhan D6) + ENCODER (D13 trai, D12 phai)
// =====================================================================
//  Khong dung SoftwareSerial vi thu vien do chiem het ngat PCINT, ma encoder can PCINT0.
//  Nhan: ngat PCINT2 tren D6 bat canh xuong (start bit) roi doc 8 bit ngay trong ngat (~1ms).

const long BT_BAUDS[] = {9600, 19200, 38400, 57600, 115200};
const byte DEF_BT_BAUD = 2;                       // module HC-05 (BLE) cua xe chay 38400
const byte N_BT_BAUDS = sizeof(BT_BAUDS) / sizeof(BT_BAUDS[0]);
static volatile unsigned int btBitUs = 104;      // do dai 1 bit (us)
static volatile unsigned int btFirstUs = 152;    // tu canh start toi giua bit 0 (tru ~3us vao ngat)
static volatile unsigned int btBitDelay = 103;   // cho giua 2 bit khi nhan (tru ~0.5us lenh trong vong lap)

void btSetBaud(byte i) {
  if (i >= N_BT_BAUDS) i = 0;
  unsigned int bit = (1000000L + BT_BAUDS[i] / 2) / BT_BAUDS[i];
  noInterrupts();
  btBitUs = bit;
  btFirstUs = bit * 3 / 2 > 5 ? bit * 3 / 2 - 4 : 1;
  btBitDelay = bit - 1;
  interrupts();
}

static volatile char btRxBuf[32];
static volatile byte btRxHead = 0, btRxTail = 0;

ISR(PCINT2_vect) {
  if (PIND & _BV(PD6)) return;                 // chi xu ly canh xuong = start bit
  unsigned int bitDelay = btBitDelay;
  delayMicroseconds(btFirstUs);                // toi giua bit 0 (1.5 bit, tru thoi gian vao ngat)
  uint8_t c = 0;
  for (byte i = 0; i < 8; i++) {
    c >>= 1;
    if (PIND & _BV(PD6)) c |= 0x80;
    delayMicroseconds(bitDelay);
  }
  // dang o giua stop bit -> byte xong
  byte next = (btRxHead + 1) % sizeof(btRxBuf);
  if (next != btRxTail) { btRxBuf[btRxHead] = c; btRxHead = next; }
  PCIFR = _BV(PCIF2);                          // bo cac canh trong luc doc byte
}

int btRead() {
  if (btRxHead == btRxTail) return -1;
  char c = btRxBuf[btRxTail];
  btRxTail = (btRxTail + 1) % sizeof(btRxBuf);
  return (uint8_t)c;
}

void btBegin() {
  pinMode(BT_TX_PIN, OUTPUT);
  digitalWrite(BT_TX_PIN, HIGH);   // muc nghi cua UART
  pinMode(BT_RX_PIN, INPUT_PULLUP);
  PCMSK2 |= _BV(PCINT22);
  PCIFR = _BV(PCIF2);
  PCICR |= _BV(PCIE2);
}

// Gui 1 byte 9600 8N1 (~1ms, tat ngat de dung nhip; ngat encoder bi tre chu khong mat)
void btWrite(char c) {
  const unsigned int BIT_US = btBitUs - 1;
  uint8_t oldSREG = SREG;
  cli();
  PORTD &= ~_BV(PD5); delayMicroseconds(BIT_US);               // start bit
  for (byte i = 0; i < 8; i++) {
    if (c & 1) PORTD |= _BV(PD5); else PORTD &= ~_BV(PD5);
    delayMicroseconds(BIT_US);
    c >>= 1;
  }
  PORTD |= _BV(PD5); delayMicroseconds(BIT_US);                // stop bit
  SREG = oldSREG;
}

static volatile unsigned long encL = 0, encR = 0;   // tong so xung tu luc bat nguon (hoac lenh e)
static unsigned int encSpdL = 0, encSpdR = 0;       // so xung trong 100ms gan nhat
static volatile uint8_t encPrev = 0;

ISR(PCINT0_vect) {
  uint8_t now = PINB;
  uint8_t rise = now & ~encPrev;    // chi dem canh len
  encPrev = now;
  if (rise & _BV(PB5)) encL++;   // D13 = banh TRAI
  if (rise & _BV(PB4)) encR++;   // D12 = banh PHAI
}

void encBegin() {
  pinMode(ENC_L_PIN, INPUT_PULLUP);
  pinMode(ENC_R_PIN, INPUT_PULLUP);
  encPrev = PINB;
  PCMSK0 |= _BV(PCINT4) | _BV(PCINT5);
  PCIFR = _BV(PCIF0);
  PCICR |= _BV(PCIE0);
}

void encRead(unsigned long &l, unsigned long &r) {
  noInterrupts();
  l = encL; r = encR;
  interrupts();
}

void encReset() {
  noInterrupts();
  encL = encR = 0;
  interrupts();
}

static int tgtL = 0, tgtR = 0;            // PWM dich (truoc khi nhan he so banh)
static float trimL = 100, trimR = 100;    // he so dieu toc (%) tu chinh bang encoder khi bam line
static unsigned int balOkN = 0;           // so mau 100ms hop le (chan doan)
static int balPct = 0;                     // chenh % lan do gan nhat
static char balWhy = '?';                  // ly do bo mau gan nhat
static bool balDirty = false;              // bal vua doi, chua luu EEPROM
static unsigned long balChangedAt = 0;
static bool telemetryPending = true;       // gui Bluetooth ngay
static int flameRaw = 1023;                // gia tri A0 gan nhat
static bool fireOn = false;                // dang bao lua
static byte fireCnt = 0;
static bool flameEnabled = true;             // lenh cl=0 tat, cl=1 bat. Khong luu EEPROM: bat nguon lai la BAT

// Moi 100ms: tinh toc do (xung / 100ms) cua moi banh
void encUpdate(unsigned long now) {
  static unsigned long lastAt = 0, lastL = 0, lastR = 0;
  if (now - lastAt < 100) return;
  lastAt = now;
  unsigned long l, r;
  encRead(l, r);
  encSpdL = l - lastL; encSpdR = r - lastR;
  lastL = l; lastR = r;

  // ---- DIEU TOC bang encoder ----
  // Moi banh dang chay: toc do mong muon (xung/100ms) = spd * PWM dich / base. Thieu xung -> tang he so, du -> giam.
  // Chi chinh khi banh da toi PWM dich va co xung (encoder hong thi khong chinh, tranh phong ga).
  if (T.spd > 0 && state == ST_FOLLOW && now - stateSince > 300) {
    if (tgtL > 0 && curL == tgtL && encSpdL > 0) {
      float want = (float)T.spd * tgtL / T.base;
      trimL = constrain(trimL + constrain((want - encSpdL) * 1.5f, -3.0f, 3.0f), 60.0f, 160.0f);
    }
    if (tgtR > 0 && curR == tgtR && encSpdR > 0) {
      float want = (float)T.spd * tgtR / T.base;
      trimR = constrain(trimR + constrain((want - encSpdR) * 1.5f, -3.0f, 3.0f), 60.0f, 160.0f);
    }
  } else if (state != ST_FOLLOW) { trimL = trimR = 100; }

  // ---- Tu can 2 banh ----
  // Khi bam line, PID tu bu lech nen 2 banh quay gan bang nhau -> so xung khong chenh.
  // Vi vay so "hieu suat" = xung / PWM lenh cua moi banh: banh nao ra nhieu xung hon
  // tren cung 1 muc PWM la banh manh -> giam banh do.
  static unsigned int wL = 0, wR = 0;
  static unsigned long cL = 0, cR = 0;
  static byte wN = 0;
  // Ly do bo mau (gui qua Bluetooth de xem): a=tat tu can, s=khong bam line, m=line khong o 3 mat giua,
  // t=vua doi trang thai, p=dang re gat/khong chay toi, e=encoder khong co xung
  char why = !T.ab ? 'a' : state != ST_FOLLOW ? 's'
           : (curMask == 0 || (curMask & ~0b01110) != 0) ? 'm'
           : now - stateSince <= BAL_SETTLE_MS ? 't'
           : (tgtL <= 0 || tgtR <= 0 || abs(tgtL - tgtR) > 60) ? 'p'
           : (encSpdL == 0 || encSpdR == 0) ? 'e' : 0;
  if (why) { balWhy = why; return; }                      // bo mau nay, giu cac mau da gom
  balWhy = '-';
  balOkN++;
  wL += encSpdL; wR += encSpdR; cL += tgtL; cR += tgtR;
  if (++wN < BAL_WINDOW) return;
  long effL = (long)wL * cR, effR = (long)wR * cL;
  wL = wR = 0; cL = cR = 0; wN = 0;
  if (effR <= 0) return;
  int pct = (int)((effL - effR) * 100 / effR);             // > 0: banh TRAI manh hon
  balPct = pct;
  if (logOn) { Serial.print(F("   can banh: chenh ")); Serial.print(pct); Serial.print(F("% bal=")); Serial.println(T.bal); }
  if (abs(pct) < BAL_DEADBAND) return;
  int nb = constrain(T.bal + constrain(pct / 2, -BAL_STEP_MAX, BAL_STEP_MAX), -BAL_MAX, BAL_MAX);
  if (nb != T.bal) {
    T.bal = nb;
    balDirty = true;
    balChangedAt = now;
    telemetryPending = true;
  }
}

// =====================================================================
//  4. DONG CO (moi toc do tinh theo banh PHAI; banh TRAI nhan T.leftScale %)
// =====================================================================
//  DONG CO: tang/giam toc mem, day khoi dong, phanh, xoay nhip, he so banh trai
//  Moi toc do trong code tinh theo banh PHAI; banh TRAI duoc nhan T.leftScale %

static unsigned long kickUntilL = 0, kickUntilR = 0, brakeUntil = 0;
static int kickLvlL = 0, kickLvlR = 0;
static unsigned long zeroSince = 1;  // 2 banh = 0 tu luc nao (1 = tu luc bat nguon)
static int boost = 0;
static byte boostMask = 0xFF;
static unsigned long boostChanged = 0;

void motorsBegin() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);
  stopNow();
}

// PWM co dau: duong la tien, am la lui.
static void applyMotorPwm(byte inA, byte inB, byte en, int pwm) {
  bool left = inA == IN1;
  if (left) pwmL = pwm;
  else pwmR = pwm;
  if (left ? LEFT_REVERSED : RIGHT_REVERSED) pwm = -pwm;
  digitalWrite(inA, pwm > 0 ? HIGH : LOW);
  digitalWrite(inB, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
}

// v: -255..255 (am = lui). kick: luc day toi thieu tam thoi. Banh TRAI nhan T.leftScale %, banh PHAI nhan T.rightScale %
void writeMotor(byte inA, byte inB, byte en, int v, int kick) {
  long pwm = abs(v);
  if (pwm > 0) {
    if (kick > 0) pwm = max(pwm, (long)kick);
    // Khi RE / XOAY dung he so rieng (banh ngoai can luc khac luc di thang)
    bool spinning = state == ST_TURN || state == ST_SEARCH
                    || (state == ST_AVOID && (long)tgtL * tgtR < 0);                // xoay tai cho
    bool arcing = state == ST_FOLLOW && moveFlag != MV_STRAIGHT && !T.pid;                   // re cung khi bam line
    bool left = inA == IN1;
    int scale = spinning ? (left ? T.spinL : T.spinR) : arcing ? (left ? T.leftTurn : T.rightTurn) : (left ? T.leftScale : T.rightScale);
    if (!spinning && !arcing) scale = (long)scale * (left ? 100 - T.bal : 100 + T.bal) / 100;   // tu can 2 banh
    if (T.spd > 0 && state == ST_FOLLOW) scale = (long)(scale * (left ? trimL : trimR) / 100.0f);   // dieu toc bang encoder
    pwm = max(1L, (pwm * scale + 50) / 100);
    pwm = min(pwm, (long)MAX_PWM);
  }
  applyMotorPwm(inA, inB, en, v < 0 ? -pwm : pwm);
}

static void brakeMotor(byte inA, byte inB, byte en, int duty) {
  digitalWrite(inA, LOW);
  digitalWrite(inB, LOW);
  analogWrite(en, duty);
}

void brakePins() {  // L298N: hai chan IN cung LOW va EN cao de phanh
  // Banh duoc bu (bal) dang chay nhanh hon -> phanh manh hon, banh kia phanh nhe di -> xe khong quet khi dung
  int b = constrain(abs(T.bal), 0, 100);
  int dutyL = T.bal > 0 ? 255 - 255 * b / 100 : 255;  // bal>0: banh phai manh hon -> trai phanh nhe
  int dutyR = T.bal < 0 ? 255 - 255 * b / 100 : 255;
  brakeMotor(IN1, IN2, ENA, dutyL);
  brakeMotor(IN3, IN4, ENB, dutyR);
  pwmL = pwmR = 0;
}

void brakeFor(unsigned long ms) {
  brakeUntil = millis() + ms;
  curL = curR = 0;
}

void setTarget(int l, int r) { tgtL = l; tgtR = r; }

void stopNow() {
  tgtL = tgtR = curL = curR = 0;
  brakeUntil = 0;
  writeMotor(IN1, IN2, ENA, 0, 0);
  writeMotor(IN3, IN4, ENB, 0, 0);
}

static int rampTo(int cur, int tgt) {
  if (cur == 0 && tgt != 0) return (tgt > 0 ? 1 : -1) * min(MIN_RUN_PWM, abs(tgt));  // duoi muc nay khong quay
  if ((cur > 0 && tgt < 0) || (cur < 0 && tgt > 0)) tgt = 0;                       // doi chieu: ve 0 truoc
  int step = abs(tgt) < abs(cur) ? RAMP_DOWN : RAMP_UP;
  if (tgt > cur + step) return cur + step;
  if (tgt < cur - step) return cur - step;
  return tgt;
}

void updateMotors() {
  unsigned long now = millis();
  if ((long)(brakeUntil - now) > 0) {  // dang phanh
    curL = curR = 0;
    brakePins();
    return;
  }
  // XOAY NHIP (re gat, tim line): xoay roi phanh luan phien -> khong quet qua line
  if (ROT_PULSE_MODE && (state == ST_TURN || state == ST_SEARCH) && (long)tgtL * tgtR < 0) {
    bool on = (now % (ROT_PULSE_ON_MS + ROT_PULSE_OFF_MS)) < ROT_PULSE_ON_MS;
    if (on) {
      int p = max(abs(tgtL), ROT_PULSE_PWM);
      writeMotor(IN1, IN2, ENA, tgtL > 0 ? p : -p, 0);
      writeMotor(IN3, IN4, ENB, tgtR > 0 ? p : -p, 0);
    } else {
      brakePins();  // phanh -> dung han giua 2 nhip
    }
    curL = tgtL; curR = tgtR;
    zeroSince = 0;
    return;
  }
  int oldL = curL, oldR = curR;
  curL = rampTo(curL, tgtL);
  curR = rampTo(curR, tgtR);
  if (tgtL == 0 && abs(curL) < MIN_RUN_PWM) curL = 0;
  if (tgtR == 0 && abs(curR) < MIN_RUN_PWM) curR = 0;

  bool standing = (oldL == 0 && oldR == 0);
  if (!standing) zeroSince = 0;
  else if (zeroSince == 0) zeroSince = now;
  bool rotating = ((long)tgtL * tgtR < 0);
  bool strong = rotating || (standing && now - zeroSince > 150);
  if (oldL == 0 && curL != 0 && (standing || rotating)) {
    kickUntilL = now + (strong ? KICK_MS : SOFT_KICK_MS);
    kickLvlL = strong ? KICK_PWM : SOFT_KICK_PWM;
  }
  if (oldR == 0 && curR != 0 && (standing || rotating)) {
    kickUntilR = now + (strong ? KICK_MS : SOFT_KICK_MS);
    kickLvlR = strong ? KICK_PWM : SOFT_KICK_PWM;
  }
  writeMotor(IN1, IN2, ENA, curL, (long)(kickUntilL - now) > 0 ? kickLvlL : 0);
  writeMotor(IN3, IN4, ENB, curR, (long)(kickUntilR - now) > 0 ? kickLvlR : 0);
}

void resetBoost(unsigned long from) { boost = 0; boostMask = 0xFF; boostChanged = from; }

// Xoay tai cho ve phia dir (1 = PHAI, -1 = TRAI) voi luc p; cam bien khong doi lau -> tang dan luc
void rotate(int dir, int p) {
  unsigned long now = millis();
  if (curMask != boostMask) {          // cam bien doi -> xe dang quay -> bo luc them
    boostMask = curMask;
    boostChanged = now;
    boost = 0;
  } else if ((long)(now - boostChanged) > (long)ROT_STUCK_MS) {
    int mx = (curMask == 0) ? 20 : ROT_BOOST_MAX;  // mat line: cam bien luon dung yen -> chi tang it
    boost = min(boost + ROT_BOOST_STEP, mx);
    boostChanged = now;
  }
  int q = min(p + boost, 255);
  setTarget(dir * q, -dir * q);
}

// =====================================================================
//  5. CAM BIEN DO LINE
// =====================================================================
void sensorsBegin() {
  for (byte i = 0; i < 5; i++) if (LINE_USE[i]) pinMode(LINE_PINS[i], INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
}

byte rawMask() {
  byte m = 0;
  for (byte i = 0; i < 5; i++)
    if (LINE_USE[i] && digitalRead(LINE_PINS[i]) == lineActive) m |= 1 << i;
  return m;
}

byte usedMask() {
  byte m = 0;
  for (byte i = 0; i < 5; i++) if (LINE_USE[i]) m |= 1 << i;
  return m;
}

bool maskToErr(byte m, float &err) {
  float sum = 0;
  byte n = 0;
  for (byte i = 0; i < 5; i++)
    if ((m >> i) & 1) { sum += LINE_POS[i]; n++; }
  if (n == 0) return false;
  err = sum / n;
  return true;
}

// Tu nhan muc cua line: da so mat dang nhin NEN -> muc nguoc lai la LINE
void detectPolarity() {
  byte used = 0, low = 0;
  for (byte i = 0; i < 5; i++) {
    if (!LINE_USE[i]) continue;
    used++;
    byte c = 0;
    for (byte k = 0; k < 20; k++) { if (digitalRead(LINE_PINS[i]) == LOW) c++; delay(1); }
    if (c > 10) low++;
  }
  if (low != used && low != 0) lineActive = (low * 2 > used) ? HIGH : LOW;
  Serial.print(F("LINE = ")); Serial.println(lineActive == LOW ? F("LOW") : F("HIGH"));
  if (low == used || low == 0) Serial.println(F("!! Tat ca mat doc giong nhau -> dung mac dinh. Kiem tra cam bien!"));
}

// =====================================================================
//  6. SIEU AM + SERVO + DUNG LAI KHI GAP VAT CAN
// =====================================================================
//  Bam line ma sieu am thay vat trong T.dist cm (2 lan do lien tiep) -> DUNG LAI,
//  servo quay tu tu TRAI -> PHAI -> ve GIUA (90 do), do lai phia truoc:
//    con vat -> av=1: ne vong qua vat (muc 7b), av=0: quay servo tiep | het vat -> tha servo va bam line tiep.
//  Thu vien Servo chiem Timer1 -> chan D10 (ENA) mat PWM. Vi vay chi gan servo khi XE DUNG,
//  tha servo xong thi TAT ngat Servo va tra Timer1 ve mac dinh -> ENA chay PWM lai binh thuong.
static Servo servo;
static int servoAngle = SERVO_CENTER;
static int distCm = 999;
static unsigned long lastPingAt = 0;
static byte obsCount = 0, obsStep = 0;
static unsigned long obsAt = 0;

void servoAttach() {
  if (servo.attached()) return;
  servo.write(servoAngle);
  servo.attach(SERVO_PIN);
}

void servoRelease() {
  if (servo.attached()) servo.detach();
  TIMSK1 &= ~_BV(OCIE1A);           // thu vien khong tu tat ngat tren Uno -> ngat reset Timer1, mat PWM D10
  TCCR1A = _BV(WGM10);              // Timer1: PWM 8 bit phase correct (mac dinh Arduino)
  TCCR1B = _BV(CS11) | _BV(CS10);   // chia 64 -> ~490Hz
}

// Quay TU TU toi goc target (moi buoc 2 do). Tra ve true khi da toi noi
static bool servoStepTo(int target) {
  static unsigned long last = 0;
  if (servoAngle == target) return true;
  if (millis() - last < SERVO_STEP_MS) return false;
  last = millis();
  if (servoAngle < target) servoAngle = min(servoAngle + 2, target);
  else servoAngle = max(servoAngle - 2, target);
  servo.write(servoAngle);
  return servoAngle == target;
}

// Luc bat nguon: servo quay qua lai roi ve 90 do, roi tha servo
static void startupSignal() {
  servoAngle = SERVO_CENTER;
  servoAttach();
  servo.write(SERVO_CENTER); delay(300);
  servo.write(SERVO_LEFT);   delay(600);
  servo.write(SERVO_RIGHT);  delay(900);
  servo.write(SERVO_CENTER); delay(500);
  servoRelease();
}

// Tra ve cm, 999 = khong nhan duoc echo trong thoi gian cho. (Cam bien nay tre ~2ms truoc khi echo len)
static int pingDistanceCm(unsigned long timeoutUs) {
  lastPingAt = millis();
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, timeoutUs);
  if (us == 0) return 999;
  return max(2UL, us / 58);
}

void setState(State s);
void startFollow();
void startAvoid(int side, int frontCm);
static int obsDistL = 0, obsDistR = 0;   // khoang trong ben TRAI / PHAI do luc quet servo

static void startObstacle() {
  Serial.print(F(">> VAT CAN ")); Serial.print(distCm); Serial.println(F("cm -> DUNG, QUAY SERVO"));
  stopNow();
  brakeFor(BRAKE_MS);
  setState(ST_OBSTACLE);
  obsStep = 0;
  servoAttach();
}

// Chay moi LOOP_MS khi state == ST_OBSTACLE: xe dung yen, servo quet roi do lai phia truoc
static void obstacleStep(unsigned long now) {
  setTarget(0, 0);
  switch (obsStep) {
    case 0: if (servoStepTo(SERVO_LEFT)) { obsDistL = pingDistanceCm(19000UL); obsStep = 1; } break;   // TRAI: do
    case 1: if (servoStepTo(SERVO_RIGHT)) { obsDistR = pingDistanceCm(19000UL); obsStep = 2; } break;  // PHAI: do
    case 2: if (servoStepTo(SERVO_CENTER)) { obsStep = 3; obsAt = now; } break;  // ve GIUA 90 do
    case 3:                                                            // cho on dinh roi do phia truoc
      if (now - obsAt < 300) break;
      distCm = pingDistanceCm(19000UL);
      if (distCm <= T.dist) {
        Serial.print(F("   con vat can ")); Serial.print(distCm);
        Serial.print(F("cm | trai=")); Serial.print(obsDistL);
        Serial.print(F(" phai=")); Serial.println(obsDistR);
        if (T.av) startAvoid(obsDistL > obsDistR ? -1 : 1, distCm);   // ben nao trong hon thi ne ben do (bang nhau -> PHAI)
        else {                                                  // khong ne: quay servo tiep, cho vat duoc lay ra
          Serial.println(F("   av=0 (tat ne) -> cho vat duoc lay ra. Go av=1 de bat ne"));
          obsStep = 0;
        }
      } else {
        Serial.println(F(">> HET VAT CAN -> BAM LINE TIEP"));
        startFollow();
      }
      break;
  }
}

// Goi moi vong loop: khi dang bam line, do sieu am moi US_PERIOD_MS, 2 lan lien tiep thay vat thi dung lai
static void updateObstacle(unsigned long now) {
  if (state != ST_FOLLOW) { obsCount = 0; return; }
  if (now - lastPingAt < US_PERIOD_MS) return;
  distCm = pingDistanceCm((T.dist + 1) * 58UL + 4000UL);
  obsCount = distCm <= T.dist ? obsCount + 1 : 0;
  if (obsCount >= 2) { obsCount = 0; startObstacle(); }
}

// =====================================================================
//  7. BAM LINE theo co huong + re gat + tim line
// =====================================================================
//  BAM LINE theo CO HUONG + RE GAT (xoay tai cho) + TIM LINE
//  - Line o giua         -> THANG: 2 banh T.base
//  - Line lech trai/phai -> RE: ca hai banh tien, banh trong cham hon
//  - Line ra mat ngoai   -> xoay tai cho ve phia do
//  - Mat line khi dang RE ben nao -> xoay tiep ben do; dang THANG -> di tiep GAP_MS roi ngo tim


static const char *const MOVE_NAMES[] = {"THANG", "RE TRAI", "RE PHAI"};
static unsigned long lostSince = 0, allLineSince = 0;
static int turnDir = 1;
static unsigned long turnLastSeen = 0;
static byte sweepNo = 0;
static int sweepDir = 1;

void setState(State s) {
  state = s;
  stateSince = millis();
  telemetryPending = true;               // gui ngay trang thai moi (vd co vat can / het vat can) qua Bluetooth
}

static void setMove(Move m) {
  if (m == moveFlag) return;
  moveFlag = m;
  if (logOn) { Serial.print(F(">> ")); Serial.println(MOVE_NAMES[m]); }
}

static float preErr = 0;   // sai so lan truoc (PID)

void startFollow() {
  servoRelease();
  preErr = 0;
  curMask = rawMask();
  lostSince = allLineSince = 0;
  moveFlag = MV_STRAIGHT;
  setState(ST_FOLLOW);
}

static void stopVehicle();  // dinh nghia o phan 8

void startTurn(int dir) {
  turnDir = dir;
  turnLastSeen = millis();
  brakeFor(BRAKE_MS);  // dung han roi moi xoay -> khong troi toi, xoay dung cho
  resetBoost(millis() + BRAKE_MS);
  setState(ST_TURN);
}

void startSearch(int dir) {
  sweepNo = 1;
  sweepDir = dir;
  brakeFor(BRAKE_MS);
  resetBoost(millis() + BRAKE_MS);
  setState(ST_SEARCH);
  Serial.println(F(">> MAT LINE -> NGO QUA LAI TIM"));
}

void backToFollow() {
  brakeFor(BRAKE_MS);  // phanh cho het quay -> khong vuot line
  preErr = 0;
  lostSince = 0;
  setState(ST_FOLLOW);
}

// PID MEM: 2 banh luon chay toi, chenh toc do tang dan theo do lech.
//   trai = base + PID, phai = base - PID (line lech PHAI: err > 0 -> banh trai nhanh -> re phai)
// Khong cho banh trong xuong duoi MIN_RUN_PWM (duoi muc nay banh dung han) -> xe khong bi giat.
static void pidSteer(float err) {
  float corr = T.kp * err + T.kd * (err - preErr);
  preErr = err;
  int l = constrain((int)(T.base + corr), MIN_RUN_PWM, T.arc);
  int r = constrain((int)(T.base - corr), MIN_RUN_PWM, T.arc);
  setMove(err <= -0.25 ? MV_LEFT : err >= 0.25 ? MV_RIGHT : MV_STRAIGHT);  // nho huong de xu ly mat line
  setTarget(l, r);
}

void followStep(bool seen, float err, unsigned long now) {
  if (seen) {
    lostSince = 0;
    if (curMask == usedMask()) {  // tat ca mat deu bao line qua lau -> cam bien sai / xe bi nhac len
      if (allLineSince == 0) allLineSince = now;
      if (now - allLineSince >= ALL_LINE_MS) {
        Serial.println(F("!! TAT CA MAT DEU BAO LINE -> DUNG. Kiem tra cam bien, 'g' de chay lai"));
        stopVehicle();
        return;
      }
    } else allLineSince = 0;

    float spinErr = T.pid ? PID_SPIN_R : TURN_ERR;
    if (err <= -spinErr || err >= spinErr) {  // line ra mat ngoai cung -> xoay tai cho
      setMove(err > 0 ? MV_RIGHT : MV_LEFT);
      startTurn(err > 0 ? 1 : -1);
    } else if (T.pid) {                         // PID mem
      pidSteer(err);
    } else if (err <= -CENTER_BAND) {           // line o mat ben TRAI -> re trai
      setMove(MV_LEFT);
      setTarget(ARC_INNER_PWM, T.arc);
    } else if (err >= CENTER_BAND) {            // line o mat ben PHAI -> re phai
      setMove(MV_RIGHT);
      setTarget(T.arc, ARC_INNER_PWM);
    } else {                                    // line o giua -> di thang
      setMove(MV_STRAIGHT);
      setTarget(T.base, T.base);
    }
    return;
  }

  // Khong mat nao thay line
  if (lostSince == 0) lostSince = now;
  if (moveFlag == MV_LEFT) { startTurn(-1); return; }   // dang re trai -> re trai tiep
  if (moveFlag == MV_RIGHT) { startTurn(1); return; }   // dang re phai -> re phai tiep
  if (now - lostSince < GAP_MS) setTarget(T.base, T.base);  // dang di thang: line lot khe -> di tiep chut
  else startSearch(lastSide);                               // van mat -> ngo qua lai tim
}

void turnStep(bool seen, float err, unsigned long now) {
  if (seen) {
    turnLastSeen = now;
    if (err * turnDir <= TURN_EXIT) {  // line ve giua (hoac lo sang ben kia) -> xong
      backToFollow();
      return;
    }
    rotate(turnDir, fabs(err) <= 1.0 ? ROT_SLOW_PWM : ROT_PWM);  // gan toi -> cham lai
  } else {
    if (now - turnLastSeen > TURN_LOST_MS) startSearch(-turnDir);  // xoay lau khong thay -> phia kia
    else rotate(turnDir, ROT_PWM);
  }
}

void searchStep(bool seen, unsigned long now) {
  if (seen) {
    Serial.println(F(">> THAY LINE"));
    turnDir = sweepDir;  // xoay tiep cung chieu toi khi line vao giua
    turnLastSeen = now;
    setState(ST_TURN);
    return;
  }
  if (sweepNo <= SWEEP_COUNT && (long)(now - stateSince) >= (long)(SWEEP_MS * sweepNo + BRAKE_MS)) {
    sweepNo++;
    sweepDir = -sweepDir;
    brakeFor(BRAKE_MS);
    resetBoost(now + BRAKE_MS);
    stateSince = now;
  }
  rotate(sweepDir, ROT_PWM);
}

// =====================================================================
//  7b. NE VAT CAN BANG ENCODER (vat ~10x10cm tren doan thang)
// =====================================================================
//  side = 1: ne ben PHAI, -1: ne ben TRAI. Xe di hinh chu U quanh vat:
//  DUONG DI HINH CHU NHAT (goc 90 do):
//   0. xoay 90 do ra phia side         (T.e90 xung neu xoay PHAI, T.e90L neu xoay TRAI)
//   1. di thang T.avSide cm            (ra khoi line)
//   2. xoay 90 do nguoc lai            (song song line)
//   3. di thang avFront + T.avPass cm  (qua vat: khoang cach toi vat + phan sau khi toi ngang vat)
//   4. xoay 90 do nguoc lai            (huong ve line)
//   5. di thang toi khi mat line thay line (toi da T.avSide + 20 cm)
//   6. di them T.avAxle cm             (truc banh nam tren line)
//   -> xoay ve phia side (startTurn) cho toi khi line vao giua -> bam line tiep
//  Moi doan: phanh, nghi AV_SETTLE_MS, ghi lai so encoder, roi chay toi khi du so xung.
//  Di thang: so sanh xung 2 banh, banh nao nhanh hon thi bot luc -> xe di thang.
//  Di thang ma sieu am thay vat khac phia truoc -> dung cho, het vat thi di tiep doan dang do.

static int avSide = 1;
static int avFront = 0;                  // cm: khoang cach toi vat luc bat dau ne
static byte avStep = 0;
static long avDl = 0, avDr = 0;          // xung 2 banh da chay trong doan hien tai
static unsigned long avMoveAt = 0;       // luc bat dau chay doan hien tai
static bool avMoving = false;
static unsigned long avAt = 0, avL0 = 0, avR0 = 0;
static const byte AV_STEPS = 7;
static bool avBlocked = false;           // dang dung cho vi co vat phia truoc trong luc ne
static byte avHits = 0;                  // so lan do lien tiep nguoc voi avBlocked

static unsigned long cmToPulses(int cm) { return ((unsigned long)cm * T.ep10 + 5) / 10; }

void startAvoid(int side, int frontCm) {
  avFront = constrain(frontCm, 0, 100);
  servoRelease();                       // tra Timer1 cho ENA truoc khi chay dong co
  avSide = side;
  avStep = 0;
  avMoving = false;
  avBlocked = false;
  avHits = 0;
  avAt = millis();
  brakeFor(BRAKE_MS);
  setState(ST_AVOID);
  Serial.print(F(">> NE VAT BEN ")); Serial.print(side > 0 ? F("PHAI") : F("TRAI"));
  Serial.print(F(" | vat cach ")); Serial.print(avFront);
  Serial.print(F("cm -> di doc ")); Serial.print(avFront + T.avPass); Serial.println(F("cm"));
}

static void avoidNext(unsigned long now) {
  avStep++;
  avMoving = false;
  avHits = 0;
  avAt = now;
  brakeFor(AV_BRAKE_MS);
  telemetryPending = true;               // gui ngay buoc moi + so xung cua doan vua xong qua Bluetooth
  if (logOn) {
    Serial.print(F("   ne: xong buoc ")); Serial.print(avStep);
    Serial.print(F(" | xung trai=")); Serial.print(avDl); Serial.print(F(" phai=")); Serial.println(avDr);
  }
  if (avStep >= AV_STEPS) {
    Serial.println(F(">> NE XONG -> XOAY VE LINE"));
    setMove(avSide > 0 ? MV_RIGHT : MV_LEFT);
    startTurn(avSide);                  // xoay ve huong cu toi khi line vao giua
  }
}

// Chi goi o doan di thang: servo da tha o giua nen cam bien dang nhin thang truoc mat.
// 2 lan do lien tiep thay vat trong T.dist cm -> dung cho; 2 lan lien tiep thay trong -> di tiep.
static bool avoidBlocked(unsigned long now) {
  if (now - lastPingAt < US_PERIOD_MS) return avBlocked;
  distCm = pingDistanceCm((T.dist + 1) * 58UL + 4000UL);
  if ((distCm <= T.dist) == avBlocked) avHits = 0;
  else if (++avHits >= 2) {
    avHits = 0;
    avBlocked = !avBlocked;
    telemetryPending = true;
    Serial.println(avBlocked ? F(">> NE: CO VAT PHIA TRUOC -> DUNG CHO") : F(">> NE: HET VAT -> DI TIEP"));
  }
  return avBlocked;
}

void avoidStep(bool seen, unsigned long now) {
  if (!avMoving) {                       // dang nghi giua 2 doan
    setTarget(0, 0);
    // Cho xe DUNG HAN theo encoder (khong doi xung trong 80ms) roi moi do doan moi. Toi da 600ms phong encoder hong.
    static unsigned long sLast = 0, sSame = 0;
    unsigned long sl, sr;
    encRead(sl, sr);
    if (sl + sr != sLast || sSame < avAt) { sLast = sl + sr; sSame = now; }
    if (now - avAt < AV_BRAKE_MS + 20) return;
    if (now - sSame < 80 && now - avAt < 600) return;
    encRead(avL0, avR0);
    avMoving = true;
    avMoveAt = now;
  }
  unsigned long l, r;
  encRead(l, r);
  long dl = l - avL0, dr = r - avR0;
  unsigned long done = (dl + dr) / 2;
  avDl = dl; avDr = dr;

  static unsigned long lastSum = 0, movedAt = 0;   // encoder dung yen qua lau -> bao loi, dung xe
  bool straight = avStep == 1 || avStep == 3 || avStep == 5 || avStep == 6;
  if (straight && avoidBlocked(now)) {   // phanh cho; so xung da di van giu nguyen, dung cho khong tinh la ket banh
    setTarget(0, 0);
    brakeFor(AV_BRAKE_MS);
    lastSum = l + r;
    movedAt = now;
    return;
  }
  if (l + r != lastSum || now - avMoveAt <= 20) { lastSum = l + r; movedAt = now; }
  else if (now - movedAt > 1500) {
    Serial.print(F("!! NE: ENCODER KHONG DOI 1.5s o buoc ")); Serial.print(avStep);
    Serial.print(F(" (ENC_L=")); Serial.print(l); Serial.print(F(" ENC_R=")); Serial.print(r);
    Serial.println(F(") -> DUNG. Banh ket / luc yeu / day encoder?"));
    stopVehicle();
    return;
  }

  int spinDir = 0;                       // 0 = di thang
  unsigned long need = 0;
  switch (avStep) {
    case 0: spinDir = avSide;  break;
    case 1:                    need = cmToPulses(T.avSide); break;

    case 2: spinDir = -avSide; break;
    case 3:                    need = cmToPulses(avFront + T.avPass); break;   // toi ngang vat + di them qua vat
    case 4: spinDir = -avSide; break;
    case 5:
      if (seen) { avoidNext(now); return; }                  // cat qua line
      need = cmToPulses(T.avSide + 20);
      if (done >= need) {
        Serial.println(F("!! NE: KHONG THAY LINE -> TIM LINE"));
        startSearch(avSide);
        return;
      }
      break;
    case 6:                    need = cmToPulses(T.avAxle); break;
  }

  if (spinDir) {
    need = spinDir > 0 ? T.e90 : T.e90L;   // xoay 90 do PHAI / TRAI dung so xung rieng
    // Goc xoay ~ trung binh xung 2 banh. Cuong chinh 2 banh bang encoder: banh nao di nhieu xung hon thi bot luc,
    // banh kia them luc -> xe xoay TAI CHO, khong lech tam, khong banh nao troi them sau khi dung.
    if (done >= need) { avoidNext(now); return; }
    int c = constrain((int)(dl - dr) * AV_KS, -AV_KS_MAX, AV_KS_MAX);
    setTarget(spinDir * (AV_SPIN_PWM - c), -spinDir * (AV_SPIN_PWM + c));
    curL = tgtL; curR = tgtR;             // dat thang PWM dich (khong qua duong doc tang toc) -> moi lan xoay khoi dong giong nhau
    return;
  } else {
    int c = constrain((int)(dl - dr) * AV_KS, -AV_KS_MAX, AV_KS_MAX);  // banh trai nhanh hon -> bot trai, them phai
    setTarget(AV_DRIVE_PWM - c, AV_DRIVE_PWM + c);
    curL = tgtL; curR = tgtR;             // nhu tren: khoi dong dut khoat, khong doc tang toc
  }
  if (avStep != 5 && done >= need) avoidNext(now);
}

// Moi LOOP_MS: doc mat line, tinh sai so, chay buoc cua trang thai hien tai, cap nhat dong co
void controlStep() {
  unsigned long now = millis();
  curMask = rawMask() | latchMask;  // ca nhung lan line luot qua giua 2 buoc
  latchMask = 0;
  float err = 0;
  bool seen = maskToErr(curMask, err);
  if (seen) {
    lastErr = err;
    if (err > 0.1) lastSide = 1;
    else if (err < -0.1) lastSide = -1;
  }
  switch (state) {
    case ST_STOP:   setTarget(0, 0); break;
    case ST_FOLLOW: followStep(seen, err, now); break;
    case ST_TURN:   turnStep(seen, err, now); break;
    case ST_SEARCH: searchStep(seen, now); break;
    case ST_OBSTACLE: obstacleStep(now); break;
    case ST_AVOID: avoidStep(seen, now); break;
  }
  updateMotors();
}

// =====================================================================
static const uint16_t TUNE_MAGIC = 0xB114;  // doi so nay khi doi cau truc Tune
static const int EEPROM_ADDR = 64;
static const int16_t AV_MAGIC = 0x5A62;     // danh dau EEPROM da co cac so ne vat
static const int16_t BAL_MAGIC = 0x4231;    // danh dau EEPROM da co so can banh

// ---------------- Bang thong so ----------------
struct Param {
  PGM_P key;
  PGM_P desc;
  int16_t Tune::*field;
  int16_t lo, hi;
};

#define PSTR_DEF(n, s) static const char n[] PROGMEM = s;
PSTR_DEF(K_base, "base")     PSTR_DEF(D_base, "toc do di thang khi bam line")
PSTR_DEF(K_arc, "arc")       PSTR_DEF(D_arc, "banh ngoai khi re (bam line)")
PSTR_DEF(K_rs, "rs")         PSTR_DEF(D_rs, "he so banh PHAI %")
PSTR_DEF(K_dist, "dist")     PSTR_DEF(D_dist, "cm: vat can gan hon -> dung lai, quay servo")
PSTR_DEF(K_pid, "pid")       PSTR_DEF(D_pid, "1 = bam line bang PID mem, 0 = kieu rac (thang/re/xoay)")
PSTR_DEF(K_kp, "kp")         PSTR_DEF(D_kp, "PID: he so ti le. Lech ma sua yeu -> tang; lac -> giam")
PSTR_DEF(K_kd, "kd")         PSTR_DEF(D_kd, "PID: he so vi phan. Lac qua lai -> tang")
PSTR_DEF(K_lq, "lq")         PSTR_DEF(D_lq, "he so banh TRAI % khi XOAY TAI CHO (2 banh nguoc chieu)")
PSTR_DEF(K_rq, "rq")         PSTR_DEF(D_rq, "he so banh PHAI % khi XOAY TAI CHO")
PSTR_DEF(K_lt, "lt")         PSTR_DEF(D_lt, "he so banh TRAI % khi RE/XOAY: re PHAI yeu -> tang")
PSTR_DEF(K_rt, "rt")         PSTR_DEF(D_rt, "he so banh PHAI % khi RE/XOAY: re TRAI gat qua -> giam")
PSTR_DEF(K_ls, "ls")         PSTR_DEF(D_ls, "he so banh TRAI %: lech PHAI -> giam, lech TRAI -> tang")
PSTR_DEF(K_av, "av")         PSTR_DEF(D_av, "1 = ne vat can, 0 = dung cho vat lay ra")
PSTR_DEF(K_e90, "e90")       PSTR_DEF(D_e90, "xung xoay 90 do sang PHAI: thieu -> tang, du -> giam")
PSTR_DEF(K_e90l, "e90l")     PSTR_DEF(D_e90l, "xung xoay 90 do sang TRAI: thieu -> tang, du -> giam")
PSTR_DEF(K_ep10, "ep10")     PSTR_DEF(D_ep10, "xung encoder khi di 10cm (day xe 1m, lay ENC chia 10)")
PSTR_DEF(K_as, "as")         PSTR_DEF(D_as, "cm ne ngang ra khoi line")
PSTR_DEF(K_ap, "ap")         PSTR_DEF(D_ap, "cm di doc them sau khi toi ngang vat. Quet duoi xe vao vat -> tang")
PSTR_DEF(K_ax, "ax")         PSTR_DEF(D_ax, "cm tu mat line toi truc banh (cat line xong di them)")
PSTR_DEF(K_ab, "ab")         PSTR_DEF(D_ab, "1 = tu can 2 banh bang encoder khi di thang, 0 = tat")
PSTR_DEF(K_spd, "spd")       PSTR_DEF(D_spd, "xung encoder/100ms moi banh khi di toc do base (dieu toc), 0 = tat")
PSTR_DEF(K_fire, "fire")     PSTR_DEF(D_fire, "nguong cam bien lua A0: A0 < nguong -> bao lua qua Bluetooth (1 = tat)")
PSTR_DEF(K_bal, "bal")       PSTR_DEF(D_bal, "% can banh (tu hoc): + = bot TRAI them PHAI. bal=0 de hoc lai")

static const Param PARAMS[] = {
  {K_base, D_base, &Tune::base, 50, 200},
  {K_arc, D_arc, &Tune::arc, 50, 200},
  {K_ls, D_ls, &Tune::leftScale, 5, 100},
  {K_rs, D_rs, &Tune::rightScale, 5, 100},
  {K_pid, D_pid, &Tune::pid, 0, 1},
  {K_kp, D_kp, &Tune::kp, 0, 300},
  {K_kd, D_kd, &Tune::kd, 0, 500},
  {K_dist, D_dist, &Tune::dist, 5, 150},
  {K_lq, D_lq, &Tune::spinL, 10, 150},
  {K_rq, D_rq, &Tune::spinR, 10, 150},
  {K_lt, D_lt, &Tune::leftTurn, 10, 150},
  {K_rt, D_rt, &Tune::rightTurn, 10, 150},
  {K_av, D_av, &Tune::av, 0, 1},
  {K_e90, D_e90, &Tune::e90, 1, 500},
  {K_e90l, D_e90l, &Tune::e90L, 1, 500},
  {K_ep10, D_ep10, &Tune::ep10, 1, 500},
  {K_as, D_as, &Tune::avSide, 5, 100},
  {K_ap, D_ap, &Tune::avPass, 5, 150},
  {K_ax, D_ax, &Tune::avAxle, 0, 30},
  {K_ab, D_ab, &Tune::ab, 0, 1},
  {K_bal, D_bal, &Tune::bal, -40, 40},
  {K_spd, D_spd, &Tune::spd, 0, 60},
  {K_fire, D_fire, &Tune::flame, 1, 1023},
};
static const byte N_PARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);

void tuneDefaults() {
  T.magic = TUNE_MAGIC;
  T.base = DEF_BASE; T.arc = DEF_ARC; T.leftScale = DEF_LEFT_SCALE;
  T.rightScale = DEF_RIGHT_SCALE;
  T.leftTurn = DEF_LEFT_TURN; T.rightTurn = DEF_RIGHT_TURN;
  T.spinL = DEF_SPIN_L; T.spinR = DEF_SPIN_R;
  T.dist = DEF_DIST;
  T.pid = DEF_PID; T.kp = DEF_KP; T.kd = DEF_KD;
  T.av = DEF_AV; T.e90 = DEF_E90; T.ep10 = DEF_EP10;
  T.avSide = DEF_AV_SIDE; T.avPass = DEF_AV_PASS; T.avAxle = DEF_AV_AXLE;
  T.e90L = DEF_E90L;
  T.ab = DEF_AB; T.bal = 0; T.balMagic = BAL_MAGIC; T.spd = DEF_SPD; T.flame = DEF_FLAME;
  T.btBaud = DEF_BT_BAUD;
  T.avMagic = AV_MAGIC;
}

void tuneLoad() {
  EEPROM.get(EEPROM_ADDR, T);
  if (T.rightScale < 5 || T.rightScale > 100) T.rightScale = DEF_RIGHT_SCALE;
  if (T.dist < 5 || T.dist > 150) T.dist = DEF_DIST;
  if (T.pid < 0 || T.pid > 1) T.pid = DEF_PID;
  if (T.kp < 0 || T.kp > 300) T.kp = DEF_KP;
  if (T.kd < 0 || T.kd > 500) T.kd = DEF_KD;
  if (T.spinL < 10 || T.spinL > 150) T.spinL = DEF_SPIN_L;
  if (T.spinR < 10 || T.spinR > 150) T.spinR = DEF_SPIN_R;
  if (T.leftTurn < 10 || T.leftTurn > 150) T.leftTurn = DEF_LEFT_TURN;      // EEPROM cu chua co 2 so nay
  if (T.rightTurn < 10 || T.rightTurn > 150) T.rightTurn = DEF_RIGHT_TURN;
  if (T.avMagic != AV_MAGIC) {             // EEPROM cu chua co cac so ne vat (o trong = 0) -> mac dinh
    T.av = DEF_AV; T.e90 = DEF_E90; T.ep10 = DEF_EP10;
    T.avSide = DEF_AV_SIDE; T.avPass = DEF_AV_PASS; T.avAxle = DEF_AV_AXLE;
    T.avMagic = AV_MAGIC;
  }
  if (T.av < 0 || T.av > 1) T.av = DEF_AV;
  if (T.e90 < 1 || T.e90 > 500) T.e90 = DEF_E90;
  if (T.e90L < 1 || T.e90L > 500) T.e90L = DEF_E90L;                     // EEPROM cu chua co so nay
  if (T.balMagic != BAL_MAGIC) { T.ab = DEF_AB; T.bal = 0; T.balMagic = BAL_MAGIC; }   // EEPROM cu chua co
  if (T.btBaud < 0 || T.btBaud >= N_BT_BAUDS) T.btBaud = DEF_BT_BAUD;
  if (T.ab < 0 || T.ab > 1) T.ab = DEF_AB;
  if (T.spd < 0 || T.spd > 60) T.spd = DEF_SPD;
  if (T.flame < 1 || T.flame > 1023) T.flame = DEF_FLAME;   // EEPROM cu chua co
  if (T.bal < -BAL_MAX || T.bal > BAL_MAX) T.bal = 0;
  if (T.ep10 < 1 || T.ep10 > 500) T.ep10 = DEF_EP10;
  if (T.avSide < 5 || T.avSide > 100) T.avSide = DEF_AV_SIDE;
  if (T.avPass < 5 || T.avPass > 150) T.avPass = DEF_AV_PASS;
  if (T.avAxle < 0 || T.avAxle > 30) T.avAxle = DEF_AV_AXLE;
  if (T.magic != TUNE_MAGIC) {
    tuneDefaults();
    Serial.println(F("Thong so: MAC DINH (chua luu lan nao)"));
  } else {
    Serial.println(F("Thong so: doc tu EEPROM (da luu bang lenh save)"));
  }
}

// Tu luu bal khi da on dinh BAL_SAVE_MS: chi ghi o bal (EEPROM.put chi ghi byte thay doi -> it hao EEPROM)
void balAutoSave(unsigned long now) {
  if (!balDirty || now - balChangedAt < BAL_SAVE_MS) return;
  balDirty = false;
  uint16_t magic;
  EEPROM.get(EEPROM_ADDR, magic);
  if (magic != TUNE_MAGIC) { tuneSave(); return; }      // EEPROM chua co gi -> luu ca bo
  EEPROM.put(EEPROM_ADDR + offsetof(Tune, bal), T.bal);
  EEPROM.put(EEPROM_ADDR + offsetof(Tune, balMagic), T.balMagic);
  Serial.print(F("   DA TU LUU bal=")); Serial.println(T.bal);
}

void tuneSave() {
  T.magic = TUNE_MAGIC;
  EEPROM.put(EEPROM_ADDR, T);
  Serial.println(F("DA LUU thong so vao EEPROM"));
}

static void printParam(byte i) {
  char buf[12];
  strcpy_P(buf, PARAMS[i].key);
  Serial.print(F("  "));
  Serial.print(buf);
  for (byte k = strlen(buf); k < 8; k++) Serial.print(' ');
  Serial.print(F("= "));
  int v = T.*(PARAMS[i].field);
  Serial.print(v);
  for (int k = (v < 10 ? 1 : v < 100 ? 2 : v < 1000 ? 3 : v < 10000 ? 4 : 5); k < 6; k++) Serial.print(' ');
  Serial.print(F("| "));
  Serial.println((const __FlashStringHelper *)PARAMS[i].desc);
}

void tunePrint() {
  for (byte i = 0; i < N_PARAMS; i++) printParam(i);
  Serial.println(F("Doi: ten=so (vd e90=14) | save = luu | a / al = thu ne PHAI / TRAI"));
}

bool tuneSet(const char *key, long val) {
  for (byte i = 0; i < N_PARAMS; i++) {
    if (strcmp_P(key, PARAMS[i].key) != 0) continue;
    val = constrain(val, PARAMS[i].lo, PARAMS[i].hi);
    T.*(PARAMS[i].field) = (int16_t)val;
    printParam(i);
    Serial.println(F("  (chua luu - go save de luu)"));
    return true;
  }
  return false;
}

static const char *const STATE_NAMES[] = {"STOP", "FOLLOW", "TURN", "SEARCH", "OBSTACLE", "AVOID"};

void printStatus() {
  Serial.print(F("Line="));
  for (byte i = 0; i < 5; i++) Serial.print(!LINE_USE[i] ? 'x' : ((curMask >> i) & 1 ? '1' : '0'));
  Serial.print(F(" err=")); Serial.print(lastErr, 1);
  Serial.print(F(" L=")); Serial.print(curL);
  Serial.print(F(" R=")); Serial.print(curR);
  Serial.print(F(" d=")); Serial.print(distCm);
  Serial.print(F(" PWM_L=")); Serial.print(pwmL);
  Serial.print(F(" PWM_R=")); Serial.print(pwmR);
  unsigned long el, er;
  encRead(el, er);
  Serial.print(F(" ENC_L=")); Serial.print(el);
  Serial.print(F(" ENC_R=")); Serial.print(er);
  Serial.print(F(" V_L=")); Serial.print(encSpdL);
  Serial.print(F(" V_R=")); Serial.print(encSpdR);
  Serial.print(F(" A0=")); Serial.print(flameRaw); Serial.print(fireOn ? F("(LUA)") : F(""));
  Serial.print(F(" trim=")); Serial.print((int)trimL); Serial.print('/'); Serial.print((int)trimR);
  Serial.print(F(" bal=")); Serial.print(T.bal);
  Serial.print(' '); Serial.println(STATE_NAMES[state]);
}

static bool startupPending = false;     // false = KHONG tu chay khi bat nguon, cho lenh g
static bool leftTestActive = false;
static unsigned long leftTestAt = 0;
static const unsigned long LEFT_TEST_MS = 700;
static const int LEFT_TEST_PWM = 140;
static unsigned long startupAt = 0;
static const unsigned long STARTUP_DELAY_MS = 3000;

static void startVehicle() {
  if (fireOn) { Serial.println(F("!! DANG CO LUA -> khong chay. Het lua roi gui g")); startupPending = false; return; }
  if (leftTestActive) stopNow();
  leftTestActive = false;
  startupPending = false;
  startFollow();
  telemetryPending = true;
  Serial.println(F("CHAY BAM LINE"));
}

static void stopVehicle() {
  servoRelease();
  if (leftTestActive) telemetryPending = true;
  leftTestActive = false;
  startupPending = false;
  stopNow();
  brakeFor(BRAKE_MS);
  brakePins();
  setState(ST_STOP);
}

// Doc cam bien lua moi 50ms. A0 < nguong 3 lan lien tiep -> BAO LUA. Het bao khi A0 > nguong + FLAME_HYST (chong nhap nhay)
static void flameUpdate(unsigned long now) {
  static unsigned long last = 0;
  if (now - last < 50) return;
  last = now;
  flameRaw = analogRead(FLAME_PIN);
  if (!flameEnabled) return;               // da tat: van doc A0 de xem, khong bao lua
  bool was = fireOn;
  if (flameRaw < T.flame) { if (fireCnt < 3) fireCnt++; if (fireCnt >= 3) fireOn = true; }
  else if (flameRaw > T.flame + FLAME_HYST) { fireCnt = 0; fireOn = false; }
  if (fireOn != was) {
    telemetryPending = true;               // gui ngay khi doi trang thai
    Serial.print(fireOn ? F(">> CO LUA A0=") : F(">> HET LUA A0=")); Serial.println(flameRaw);
    if (fireOn && state != ST_STOP) {       // dang chay ma co lua -> DUNG NGAY (go g de chay lai sau khi het lua)
      Serial.println(F("!! CO LUA -> DUNG XE"));
      stopVehicle();
    }
  }
}

static void updateBluetooth(unsigned long now) {
  static char message[100];
  static byte sent = 0, length = 0;
  static unsigned long lastReport = 0;
  if (sent == length && (telemetryPending || now - lastReport >= 1000)) {
    if (state == ST_AVOID) {   // dang ne: gui buoc + so xung de xem tren dien thoai / web
      snprintf_P(message, sizeof(message), PSTR("NE buoc=%u xung=%ld/%ld cho=%d m=%c%c%c%c%c lua=%d a0=%d vat=1 cb=%d\r\n"), avStep, avDl, avDr, avBlocked,
                 curMask & 1 ? '1' : '0', curMask & 2 ? '1' : '0', curMask & 4 ? '1' : '0',
                 curMask & 8 ? '1' : '0', curMask & 16 ? '1' : '0', fireOn, flameRaw, flameEnabled);
    } else
    snprintf_P(message, sizeof(message), PSTR("XE=%s bal=%d ok=%u lech=%d ly=%c m=%c%c%c%c%c V=%u/%u lua=%d a0=%d vat=%d cb=%d\r\n"),
               leftTestActive ? "THU" : state == ST_STOP ? "DUNG" : "CHAY", T.bal, balOkN, balPct, balWhy,
               curMask & 1 ? '1' : '0', curMask & 2 ? '1' : '0', curMask & 4 ? '1' : '0',
               curMask & 8 ? '1' : '0', curMask & 16 ? '1' : '0', encSpdL, encSpdR, fireOn, flameRaw, state == ST_OBSTACLE, flameEnabled);
    length = strlen(message);
    sent = 0;
    lastReport = now;
    telemetryPending = false;
  }
  if (sent < length) btWrite(message[sent++]);
}

static void startLeftTest(bool reverse) {
  if (leftTestActive || state != ST_STOP) {
    Serial.println(F("Gui x truoc khi thu banh trai"));
    return;
  }
  stopVehicle();
  leftTestActive = true;
  leftTestAt = millis();
  telemetryPending = true;
  int pwm = reverse ? -LEFT_TEST_PWM : LEFT_TEST_PWM;
  applyMotorPwm(IN1, IN2, ENA, pwm);
  Serial.print(F("THU TRAI PWM_L=")); Serial.println(pwm);
}

// =====================================================================
//  MUC TEST: kiem tra phan cung theo dung chan + Bluetooth cua file nay
//   test = tat ca | test l / test r = 1 banh + encoder | test u = sieu am | test line = mat line | test bt = Bluetooth
//  Nen nhac banh xe khoi san. Xe phai dang DUNG (gui x truoc).
// =====================================================================
static void btSendStr(const __FlashStringHelper *f) {
  PGM_P p = (PGM_P)f;
  char c;
  while ((c = pgm_read_byte(p++))) btWrite(c);
}

static void testWheel(bool left) {
  unsigned long l0, r0, l1, r1;
  encRead(l0, r0);
  if (left) applyMotorPwm(IN1, IN2, ENA, 170); else applyMotorPwm(IN3, IN4, ENB, 170);
  delay(700);
  brakePins();
  encRead(l1, r1);
  unsigned long dl = l1 - l0, dr = r1 - r0;
  unsigned long own = left ? dl : dr, other = left ? dr : dl;
  Serial.print(left ? F("  Dong co TRAI chay: xung D13(trai)=") : F("  Dong co PHAI chay: xung D12(phai)="));
  Serial.print(own);
  Serial.print(left ? F("  xung D12(phai)=") : F("  xung D13(trai)="));
  Serial.println(other);
  if (own < 3 && other >= 3) Serial.println(F("  !! Encoder bi DAO: doi day D12 <-> D13"));
  else if (own < 3) Serial.println(F("  !! Khong co xung: kiem tra day encoder; banh khong quay thi kiem tra IN1-IN4, ENA/ENB"));
  else Serial.println(F("  OK (xem banh co quay TIEN khong; quay lui -> doi LEFT_REVERSED/RIGHT_REVERSED)"));
  delay(400);
}

static void testUltrasonic() {
  Serial.print(F("Sieu am (cm): "));
  for (byte i = 0; i < 5; i++) { Serial.print(pingDistanceCm(19000UL)); Serial.print(' '); delay(60); }
  Serial.println();
}

static void testLine() {
  Serial.print(F("Line (1 = thay line, x = tat): "));
  for (byte i = 0; i < 5; i++) {
    if (LINE_USE[i]) Serial.print(digitalRead(LINE_PINS[i]) == lineActive); else Serial.print('x');
    Serial.print(' ');
  }
  Serial.println();
}

static void testBluetooth() {
  Serial.print(F("Bluetooth: gui 3 dong thu qua D5 o ")); Serial.print(BT_BAUDS[T.btBaud]); Serial.println(F(" baud. Xem tren dien thoai"));
  for (byte i = 1; i <= 3; i++) {
    btSendStr(F("TEST BLUETOOTH "));
    btWrite('0' + i);
    btSendStr(F("/3\r\n"));
    Serial.print(F("   da gui ")); Serial.println(i);
    delay(500);
  }
  Serial.println(F("   Dien thoai nhan duoc = OK. Khong nhan: kiem tra TXD->D6, RXD->D5, baud (lenh bt=)"));
}

static void runTest(const char *what) {
  if (state != ST_STOP || leftTestActive) { Serial.println(F("Gui x truoc khi test")); return; }
  bool all = !*what;
  if (all) Serial.println(F("=== KIEM TRA PHAN CUNG (nen nhac banh xe khoi san) ==="));
  if (all || !strcmp(what, "l")) { Serial.println(F("1) Dong co TRAI + encoder")); testWheel(true); }
  if (all || !strcmp(what, "r")) { Serial.println(F("2) Dong co PHAI + encoder")); testWheel(false); }
  if (all || !strcmp(what, "u")) testUltrasonic();
  if (all || !strcmp(what, "line")) testLine();
  if (all || !strcmp(what, "bt")) testBluetooth();
  if (all) Serial.println(F("=== XONG ==="));
}

static void runLine(char *s) {
  // bo khoang trang dau / cuoi, chuyen ve chu thuong
  while (*s == ' ') s++;
  for (char *p = s; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
  int n = strlen(s);
  while (n > 0 && s[n - 1] == ' ') s[--n] = 0;
  if (n == 0) return;

  char *eq = strchr(s, '=');
  if (eq) {  // ten=so
    *eq = 0;
    if (!strcmp(s, "bt")) {                       // bt=9600 / 19200 / 38400 / 57600 / 115200
      long v = atol(eq + 1);
      for (byte i = 0; i < N_BT_BAUDS; i++) if (BT_BAUDS[i] == v) {
        T.btBaud = i; btSetBaud(i);
        Serial.print(F("Bluetooth baud = ")); Serial.print(v); Serial.println(F(" (go save de luu)"));
        telemetryPending = true;
        return;
      }
      Serial.println(F("Nhap bt=9600 / 19200 / 38400 / 57600 / 115200"));
      return;
    }
    if (!strcmp(s, "cl")) {                       // cl=0 tat cam bien lua, cl=1 bat
      flameEnabled = atol(eq + 1) != 0;
      fireCnt = 0; fireOn = false;
      telemetryPending = true;
      Serial.println(flameEnabled ? F("Cam bien lua: BAT") : F("Cam bien lua: TAT (xe khong dung khi co lua)"));
      return;
    }
    if (!tuneSet(s, atol(eq + 1))) { Serial.print(F("Khong co thong so: ")); Serial.println(s); }
    return;
  }
  if (!strcmp(s, "ml") || !strcmp(s, "mlr")) { startLeftTest(n == 3); return; }
  if (!strcmp(s, "a") || !strcmp(s, "al")) {   // thu ne vat ngay (khong can vat): a = PHAI, al = TRAI
    if (fireOn) { Serial.println(F("!! DANG CO LUA -> khong chay. Het lua roi gui lai")); return; }
    if (leftTestActive) stopNow();
    leftTestActive = false;
    startupPending = false;
    startAvoid(n == 2 ? -1 : 1, 0);
    telemetryPending = true;
    return;
  }
  if (!strncmp(s, "test", 4) && (s[4] == 0 || s[4] == ' ')) { runTest(s[4] ? s + 5 : s + 4); return; }
  if (!strcmp(s, "ne") || !strcmp(s, "?")) { tunePrint(); return; }
  if (!strcmp(s, "save")) { tuneSave(); return; }
  if (!strcmp(s, "reset")) { tuneDefaults(); Serial.println(F("Da tra ve MAC DINH (go save de luu)")); tunePrint(); return; }
  if (n != 1) { Serial.print(F("Lenh la: ")); Serial.println(s); return; }

  switch (s[0]) {
    case 'g': startVehicle(); break;
    case 'x': case 's':
      stopVehicle(); telemetryPending = true; Serial.println(F("DUNG"));
      break;
    case 'u':
      Serial.print(F("Sieu am 10 lan (cm): "));
      for (byte i = 0; i < 10; i++) { Serial.print(pingDistanceCm(19000UL)); Serial.print(' '); delay(60); }
      Serial.println();
      break;
    case 'l':  // in so lieu tho cac mat: so (0/1) va analog (0..1023), 30 mau moi 0.2s
      for (byte k = 0; k < 30; k++) {
        for (byte i = 0; i < 5; i++) {
          if (!LINE_USE[i]) continue;
          Serial.print('A'); Serial.print(i + 1); Serial.print('=');
          Serial.print(digitalRead(LINE_PINS[i])); Serial.print('(');
          Serial.print(analogRead(LINE_PINS[i])); Serial.print(F(") "));
        }
        Serial.println();
        delay(200);
      }
      break;
    case 'e': encReset(); Serial.println(F("Da xoa dem encoder")); break;
    case 'q': logOn = !logOn; Serial.println(logOn ? F("In trang thai: BAT") : F("In trang thai: TAT")); break;
    default: Serial.println(F("g = chay | x = dung | q = log")); break;
  }
}

// Gom ky tu thanh 1 lenh: Enter -> chay lenh. Khong co Enter (app dien thoai gui tron 1 cum) -> sau 150ms tu chay.

static void runBuf(LineBuf &b) {
  b.buf[b.len] = 0;
  if (b.fromBt) {
    Serial.print(F("[BT] ")); Serial.print(b.buf);
    bool odd = false;
    for (byte i = 0; i < b.len; i++) if ((uint8_t)b.buf[i] < 32 || (uint8_t)b.buf[i] > 126) odd = true;
    if (odd) {                                           // ky tu la -> in ma hex de do loi toc do
      Serial.print(F("  (hex:"));
      for (byte i = 0; i < b.len; i++) { Serial.print(' '); Serial.print((uint8_t)b.buf[i], HEX); }
      Serial.print(')');
    }
    Serial.println();
  }
  runLine(b.buf);
  b.len = 0;
}

static void feedChar(LineBuf &b, char c, unsigned long now) {
  b.lastAt = now;
  if (c == '\n' || c == '\r') { if (b.len) runBuf(b); }
  else if (b.len < sizeof(b.buf) - 1) b.buf[b.len++] = c;
}

void commandsUpdate() {
  static LineBuf usb = {{0}, 0, 0, false}, bt = {{0}, 0, 0, true};
  unsigned long now = millis();
  while (Serial.available()) feedChar(usb, Serial.read(), now);
  int c;
  while ((c = btRead()) >= 0) feedChar(bt, c, now);
  if (bt.len && now - bt.lastAt >= 150) runBuf(bt);   // app khong gui Enter -> tu chay sau 150ms
}

// =====================================================================
//  10. SETUP / LOOP
// =====================================================================
void setup() {
  motorsBegin();
  sensorsBegin();
  Serial.begin(115200);
  btBegin();   // Bluetooth: gui D5, nhan D6
  encBegin();
  tuneLoad();
  btSetBaud(T.btBaud);
  Serial.print(F("Bluetooth baud = ")); Serial.println(BT_BAUDS[T.btBaud]);
  startupSignal();   // servo quay qua lai roi ve 90 do
  detectPolarity();
  startupAt = millis();
  Serial.println(F("San sang. Gui g (Bluetooth hoac USB) de chay, x de dung"));
  telemetryPending = true;
}

void loop() {
  commandsUpdate();
  latchMask |= rawMask();
  unsigned long now = millis();
  if (startupPending && now - startupAt >= STARTUP_DELAY_MS) startVehicle();
  updateBluetooth(now);
  encUpdate(now);
  flameUpdate(now);
  balAutoSave(now);
  updateObstacle(now);

  static unsigned long tLoop = 0, tPrint = 0;
  if (now - tLoop >= LOOP_MS) {
    tLoop = now;
    if (!leftTestActive) controlStep();
    else if (now - leftTestAt >= LEFT_TEST_MS) {
      stopVehicle();
      Serial.println(F("HET THU BANH TRAI"));
    }
  }
  if (logOn && now - tPrint >= 500) {
    tPrint = now;
    printStatus();
  }
}
