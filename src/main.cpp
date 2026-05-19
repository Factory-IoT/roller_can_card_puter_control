// M5Stack Cardputer  ->  M5 Roller (CAN / 485) Unit  via I2C
//
// ユニット切替は platformio.ini の build_flags:
//   -DROLLER_VARIANT_CAN  : RollerCAN ユニット
//   -DROLLER_VARIANT_485  : Roller485  ユニット
// I2C モード時の register map / 既定アドレス (0x64) は両者共通なので、
// マクロは表示ラベルと将来的な分岐ポイントの確保が主目的。
//
// 機能:
//   - 速度モード:符号付き速度指定(正転/逆転)
//   - 位置モード:絶対角度指定 (POS-ABS) と現在位置からの相対角度 (POS-REL)
//   - ゆっくり加速(ramp) のオン/オフ切り替え
//   - 設定値の NVS 保存
//
// 主なキー:
//   SPACE       SPEED/POS-ABS  : モーター ON/OFF トグル
//               POS-REL        : 論理ターゲット += dPos のジョグ実行
//                                モーターが OFF のときは自動で ON にし、その瞬間の
//                                fbP を論理ターゲットの初期値として同期する。
//                                fbP の追従誤差は次回基準に乗らない(累積しない)
//   TAB         モード切替: SPEED → POS-ABS → POS-REL → SPEED
//   R           ramp ON/OFF
//   Z           setpoint を 0
//   X           符号反転
//   a/d         小ステップ(±1 rpm / ±10 deg)
//   q/e         大ステップ(±10 rpm / ±90 deg)
//   , / /       速度 ±5 rpm(全モード共有)
//   ; / .       角度 ±1 deg (細かい調整)
//   o / p       Imax ±100 mA
//   u / i       Speed Kp ±0.001  (脈動チューニング用、SPEED モードのみ意味あり)
//   h / j       Speed Ki ±0.000005
//   n / m       Speed Kd ±0.0001
//   ENTER       位置モードで指令送信(POS-REL は SPACE と同様に再ジョグ)
//
// 配線(Cardputer Grove ポート ↔ Roller Grove ポート):
//   SDA = GPIO2 (白) / SCL = GPIO1 (黄) / 5V / GND
//   Roller 本体ボタンで通信モードを "I2C" に切り替えた状態で接続すること。
//   デフォルト I2C アドレスは 0x64(本体で変更可)。
//
// 操作:
//   [SPACE] モーター ON/OFF
//   [TAB]   速度モード <-> 位置モード
//   [R]     ゆっくり加速(ramp) ON/OFF
//   [Z]     停止 / セットポイントを 0
//   [X]     符号反転(正転 <-> 逆転)
//   [N]/[M] 最大電流 -/+ 100 mA(両モード共通、デフォルト 1A)
//   速度モード時:  a/d = -/+ 1 rpm,  q/e = -/+ 10 rpm
//   位置モード時:  a/d = -/+ 10 deg, q/e = -/+ 90 deg
//                  s/w = 最大速度 -/+ 10 rpm,  ENTER = 移動開始

#include <Arduino.h>
#include <M5Cardputer.h>
#include <Preferences.h>
#include <Wire.h>

// ---- ユニット種別マクロ(両方未定義ならデフォルトで CAN) ----
#if !defined(ROLLER_VARIANT_CAN) && !defined(ROLLER_VARIANT_485)
#define ROLLER_VARIANT_CAN
#endif
#if defined(ROLLER_VARIANT_CAN) && defined(ROLLER_VARIANT_485)
#error "ROLLER_VARIANT_CAN と ROLLER_VARIANT_485 は同時に定義できません"
#endif

#if defined(ROLLER_VARIANT_CAN)
  constexpr const char* ROLLER_VARIANT_LABEL = "CAN";
#else
  constexpr const char* ROLLER_VARIANT_LABEL = "485";
#endif

namespace roller {

// レジスタアドレス / 単位の出典:
//   airpocket-soundman/stacking-cup-inspection (raspi 側ドライバ)
//   ベースは M5Stack 公式 m5stack/M5Unit-Roller (unit_rolleri2c.cpp)
//
// RollerCAN / Roller485 は内部 MCU 共通のため、I2C モードでは register map と
// 既定アドレスが同一。将来的に variant ごとにアドレスを変えたければここで分岐する。
//
// 単位スケール:
//   速度  : register = rpm * 100  (0.01 rpm 分解能)
//   電流  : register = mA  * 100  (0.01 mA 分解能)  ← mA 直で書くと実効上限 1/100 で回らない
//   位置  : register = deg * 100  (0.01 deg 分解能)
//   電圧  : register = V   * 100  (読み出しのみ)
#if defined(ROLLER_VARIANT_CAN)
constexpr uint8_t ADDR = 0x64;  // RollerCAN default
#else
constexpr uint8_t ADDR = 0x64;  // Roller485 default
#endif

// 1 バイトレジスタ
constexpr uint8_t REG_OUTPUT_EN          = 0x00;
constexpr uint8_t REG_MODE               = 0x01;
constexpr uint8_t REG_POS_RANGE_PROTECT  = 0x0A;
constexpr uint8_t REG_RESET_STALLED      = 0x0B;  // 1 を書くとストール状態を解除
constexpr uint8_t REG_STATUS             = 0x0C;  // システム状態
constexpr uint8_t REG_ERROR              = 0x0D;  // エラーコード(0=正常)
constexpr uint8_t REG_STALL_PROTECT      = 0x0F;  // ストール保護 enable
constexpr uint8_t REG_FIRMWARE_VERSION   = 0xFE;

// 4 バイト int32 レジスタ
constexpr uint8_t REG_POS_MAX_CUR    = 0x20;  // mA * 100  (位置モード最大電流)
constexpr uint8_t REG_VIN            = 0x34;  // V  * 100  (入力電圧 読み戻し)
constexpr uint8_t REG_TEMP           = 0x38;  // ℃        (温度 読み戻し)
constexpr uint8_t REG_SPEED_SET      = 0x40;  // rpm * 100 (速度モード目標)
constexpr uint8_t REG_SPEED_MAX_CUR  = 0x50;  // mA  * 100 (速度モード最大電流)
constexpr uint8_t REG_SPEED_FB       = 0x60;  // rpm * 100 (実速度)
constexpr uint8_t REG_SPEED_KP       = 0x70;  // Kp * 100,000
constexpr uint8_t REG_SPEED_KI       = 0x74;  // Ki * 10,000,000
constexpr uint8_t REG_SPEED_KD       = 0x78;  // Kd * 100,000
constexpr uint8_t REG_POS_SET        = 0x80;  // deg * 100 (位置モード目標)
constexpr uint8_t REG_POS_FB         = 0x90;  // deg * 100 (実位置)
constexpr uint8_t REG_CURRENT_SET    = 0xB0;  // mA  * 100 (電流モード目標)
constexpr uint8_t REG_CURRENT_FB     = 0xC0;  // mA  * 100 (実電流)

constexpr uint8_t MODE_SPEED    = 1;
constexpr uint8_t MODE_POSITION = 2;
constexpr uint8_t MODE_CURRENT  = 3;
constexpr uint8_t MODE_ENCODER  = 4;

// 単位スケール(共通)
constexpr int32_t CURRENT_SCALE = 100;  // mA を register 値に変換するのに掛ける係数

static bool writeBytes(uint8_t reg, const uint8_t* data, size_t len) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(data, len);
  return Wire.endTransmission() == 0;
}

static bool writeU8(uint8_t reg, uint8_t v) {
  return writeBytes(reg, &v, 1);
}

static bool writeI32(uint8_t reg, int32_t v) {
  const uint8_t b[4] = {
      static_cast<uint8_t>(v & 0xFF),
      static_cast<uint8_t>((v >> 8) & 0xFF),
      static_cast<uint8_t>((v >> 16) & 0xFF),
      static_cast<uint8_t>((v >> 24) & 0xFF),
  };
  return writeBytes(reg, b, 4);
}

static bool readBytes(uint8_t reg, uint8_t* buf, size_t len) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADDR, static_cast<uint8_t>(len)) != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static int32_t readI32(uint8_t reg) {
  uint8_t b[4] = {0, 0, 0, 0};
  if (!readBytes(reg, b, 4)) return 0;
  return static_cast<int32_t>(static_cast<uint32_t>(b[0]) |
                              (static_cast<uint32_t>(b[1]) << 8) |
                              (static_cast<uint32_t>(b[2]) << 16) |
                              (static_cast<uint32_t>(b[3]) << 24));
}

static uint8_t readU8(uint8_t reg) {
  uint8_t v = 0;
  readBytes(reg, &v, 1);
  return v;
}

}  // namespace roller

// ---- Cardputer Grove I2C ----
constexpr int PIN_SDA = 2;
constexpr int PIN_SCL = 1;

// ---- アプリケーション状態 ----
struct AppState {
  uint8_t mode = roller::MODE_SPEED;
  bool    motorOn = false;
  bool    rampOn  = false;

  // 位置モードのサブモード:false=絶対(POS-ABS)、true=相対(POS-REL)
  // POS-REL は ENTER 時に「現在位置 + positionSet」を目標として送る。
  bool    posRelative = false;

  // 速度モード(単位: 0.01 rpm)
  int32_t speedSet     = 0;
  int32_t speedApplied = 0;  // 実際に Roller に送った値(ramp の現在値)

  // 位置モード(単位: 0.01 deg / 0.01 rpm)
  int32_t positionSet   = 0;  // ABS では絶対位置、REL では delta として扱う
  int32_t posSpeedLimit = 3000;  // 30 rpm

  // POS-REL の論理ターゲット(実測 fbP ではなくこれを基準に dPos を加算する)。
  // 実位置の PID 追従誤差が次回基準に影響しないようにするためのもの。
  // 起動時 (motor OFF→ON 遷移) に fbP に同期される。
  int32_t posLogicalTarget = 0;

  // 共通:最大電流 (mA)。SPEED/POSITION 両モードで使う上限
  int32_t maxCurrent    = 1000;  // 1A

  // Speed PID(raw register 値で保持。表示時のみ実数換算)
  // 工場値で運用する場合は変更しない。ユーザーが調整したら NVS に保存し
  // 以後は起動時に適用する。
  int32_t speedKpRaw    = 0;
  int32_t speedKiRaw    = 0;
  int32_t speedKdRaw    = 0;
};

AppState st;

// 速度モードの ramp:50 ms ごとに 0.25 rpm ずつ加減速 -> 5 rpm/sec の加速度
constexpr int32_t  RAMP_STEP_PER_TICK = 25;
constexpr uint32_t RAMP_INTERVAL_MS   = 50;

// 位置モードの SW 速度制御:Roller 内部に「位置モード最大速度」レジスタが
// 無いため、目標位置を時間で線形補間して 50ms 周期で送り、所要時間を
// speedSet で決めることで速度を制限する。
constexpr uint32_t POS_RAMP_INTERVAL_MS = 50;
struct PosRamp {
  bool     active     = false;
  int32_t  startPos   = 0;   // 0.01 deg
  int32_t  targetPos  = 0;   // 0.01 deg
  uint32_t startMs    = 0;
  uint32_t durationMs = 0;
  uint32_t lastSendMs = 0;
} posRamp;

uint32_t lastRampMs = 0;
uint32_t lastUiMs   = 0;
uint32_t lastTeleMs = 0;

// テレメトリ(Roller からの読み戻し値)をキャッシュ。
// drawUi の中で毎回 I2C read するとバス占有率が上がり、Roller の内部制御を
// 妨害して脈動の原因になる。pollTelemetry() でラウンドロビン式に 1 個ずつ
// 読み、UI 描画は常にこのキャッシュを参照する。
struct Telemetry {
  int32_t fbS    = 0;  // 0.01 rpm
  int32_t fbP    = 0;  // 0.01 deg
  int32_t fbI    = 0;  // 0.01 mA
  int32_t fbVin  = 0;  // 0.01 V
  int32_t fbSpdRb= 0;  // 0.01 rpm
  uint8_t fbMode = 0;
  uint8_t fbStat = 0;
  uint8_t err    = 0;
} tele;

// ちらつき防止のためのオフスクリーンキャンバス(ダブルバッファ)。
// グローバルでは親を持たせず、pushSprite(&Display, x, y) で転送先を明示する。
// これで静的初期化順序の罠を完全に避けられる。
M5Canvas canvas;
bool canvasReady = false;

// ---- 設定の不揮発保存(NVS / Preferences) ----
// 変更が起きてから SAVE_DELAY_MS 経過後にまとめて書き込んで wear を抑える。
Preferences prefs;
bool     stateDirty = false;
uint32_t dirtyAtMs  = 0;
constexpr uint32_t SAVE_DELAY_MS = 2000;
constexpr const char* NVS_NS = "roller";

// PID 関連:ユーザーが一度でも調整したら true(NVS に保存)。
// false の間は工場値を尊重して上書きしない。
bool g_userTunedSpeedPid = false;

static void markDirty() {
  stateDirty = true;
  dirtyAtMs  = millis();
}

static void loadSettings() {
  prefs.begin(NVS_NS, true);
  st.mode          = prefs.getUChar("mode", roller::MODE_SPEED);
  st.rampOn        = prefs.getBool ("ramp", false);
  st.posRelative   = prefs.getBool ("rel",  false);
  st.speedSet      = prefs.getInt  ("spd",  0);
  st.positionSet   = prefs.getInt  ("pos",  0);
  st.posSpeedLimit = prefs.getInt  ("vmax", 3000);
  st.maxCurrent    = prefs.getInt  ("imax", 1000);
  // Speed PID:キーが存在する=以前ユーザーが調整した、と判定
  g_userTunedSpeedPid = prefs.isKey("skp");
  if (g_userTunedSpeedPid) {
    st.speedKpRaw = prefs.getInt("skp", 0);
    st.speedKiRaw = prefs.getInt("ski", 0);
    st.speedKdRaw = prefs.getInt("skd", 0);
  }
  prefs.end();
  if (st.mode != roller::MODE_SPEED && st.mode != roller::MODE_POSITION) {
    st.mode = roller::MODE_SPEED;
  }
  if (st.posSpeedLimit < 100)  st.posSpeedLimit = 100;
  if (st.maxCurrent    < 100)  st.maxCurrent    = 100;
  if (st.maxCurrent    > 3000) st.maxCurrent    = 3000;  // 安全側
}

static void saveSettings() {
  prefs.begin(NVS_NS, false);
  prefs.putUChar("mode", st.mode);
  prefs.putBool ("ramp", st.rampOn);
  prefs.putBool ("rel",  st.posRelative);
  prefs.putInt  ("spd",  st.speedSet);
  prefs.putInt  ("pos",  st.positionSet);
  prefs.putInt  ("vmax", st.posSpeedLimit);
  prefs.putInt  ("imax", st.maxCurrent);
  if (g_userTunedSpeedPid) {
    prefs.putInt("skp", st.speedKpRaw);
    prefs.putInt("ski", st.speedKiRaw);
    prefs.putInt("skd", st.speedKdRaw);
  }
  prefs.end();
  stateDirty = false;
}

// 最大電流を Roller に反映(両モード分書く)
// register 値 = mA * 100 が必要。これを直 mA で書くと実効上限が 1/100 になって回らない。
static void applyMaxCurrent() {
  int32_t raw = st.maxCurrent * roller::CURRENT_SCALE;
  roller::writeI32(roller::REG_POS_MAX_CUR,   raw);
  roller::writeI32(roller::REG_SPEED_MAX_CUR, raw);
}

// Speed PID を Roller に書き込む(ユーザー調整値を反映)
static void applySpeedPID() {
  roller::writeI32(roller::REG_SPEED_KP, st.speedKpRaw);
  roller::writeI32(roller::REG_SPEED_KI, st.speedKiRaw);
  roller::writeI32(roller::REG_SPEED_KD, st.speedKdRaw);
}

// Roller の現在の Speed PID を AppState に読み込む(工場値の表示用)
static void readSpeedPID() {
  st.speedKpRaw = roller::readI32(roller::REG_SPEED_KP);
  st.speedKiRaw = roller::readI32(roller::REG_SPEED_KI);
  st.speedKdRaw = roller::readI32(roller::REG_SPEED_KD);
}

static void maybeFlushSettings() {
  if (!stateDirty) return;
  if (millis() - dirtyAtMs < SAVE_DELAY_MS) return;
  saveSettings();
}

// ---- 前方宣言 ----
static void cancelPosRamp();

// ---- モーター制御 ----
static void setOutputEnable(bool on) {
  if (on) {
    // 念のためモードを再書き込み(電源投入直後 / モード遷移直後でも確実にする)
    roller::writeU8(roller::REG_MODE, st.mode);
    delay(2);

    // 出力許可前に最大電流をセットしておく(これを忘れるとトルク不足で回らない)
    applyMaxCurrent();
    delay(2);

    // 出力許可前にセットポイントを Roller 側に書いておく
    if (st.mode == roller::MODE_SPEED) {
      // ramp ON のときは 0 から、OFF のときは即目標値から開始
      st.speedApplied = st.rampOn ? 0 : st.speedSet;
      roller::writeI32(roller::REG_SPEED_SET, st.speedApplied);
    }
    // 位置モードはここでは目標位置を送らない。ENTER で sendPositionCommand() を呼ぶ。
    delay(2);

    roller::writeU8(roller::REG_OUTPUT_EN, 1);
    st.motorOn = true;
  } else {
    cancelPosRamp();  // 位置 SW ramp が走っていたら止める
    roller::writeU8(roller::REG_OUTPUT_EN, 0);
    st.motorOn = false;
    st.speedApplied = 0;
  }
}

static void setMode(uint8_t mode) {
  // モード切替時は必ず一旦停止(突然動き出しを防ぐ)
  setOutputEnable(false);
  roller::writeU8(roller::REG_MODE, mode);
  st.mode = mode;
  st.speedApplied = 0;
}

static void sendSpeedNow(int32_t v) {
  roller::writeI32(roller::REG_SPEED_SET, v);
  st.speedApplied = v;
}

static void cancelPosRamp() {
  posRamp.active = false;
}

// 目標位置 target に向かって、speed_001rpm の速度で滑らかに進む SW ramp を開始。
// speed_001rpm == 0 のときは速度指定なしとして即座に target を 1 回だけ書く
// (Roller 内部既定速度で動く)。
static void startPosRamp(int32_t target, int32_t speed_001rpm) {
  if (speed_001rpm == 0) {
    cancelPosRamp();
    roller::writeI32(roller::REG_POS_SET, target);
    return;
  }
  int32_t v = abs(speed_001rpm);
  int32_t startNow = roller::readI32(roller::REG_POS_FB);
  int32_t dist     = abs(target - startNow);     // 0.01 deg
  if (dist == 0) return;

  // 時間[ms] = dist[0.01deg] * 1000 / (v[0.01rpm] * 6)
  //   1 rpm = 6 deg/sec → 0.01 rpm = 0.06 deg/sec
  //   d (0.01deg) = d/100 deg, v (0.01rpm) = v*0.06 deg/sec
  //   t = (d/100) / (v*0.06) = d / (v*6) sec = d*1000/(v*6) ms
  uint64_t duration = (uint64_t)dist * 1000ULL / ((uint64_t)v * 6ULL);
  if (duration < 10)    duration = 10;
  if (duration > 60000) duration = 60000;  // 安全上限 60s

  posRamp.active     = true;
  posRamp.startPos   = startNow;
  posRamp.targetPos  = target;
  posRamp.startMs    = millis();
  posRamp.durationMs = (uint32_t)duration;
  posRamp.lastSendMs = 0;  // 次の updatePosRamp で即座に最初の中間値を送る
}

// loop から呼ぶ。50ms 周期で中間位置を計算して書き込む。
static void updatePosRamp() {
  if (!posRamp.active) return;
  if (!st.motorOn || st.mode != roller::MODE_POSITION) {
    cancelPosRamp();
    return;
  }
  uint32_t now = millis();
  if (now - posRamp.lastSendMs < POS_RAMP_INTERVAL_MS) return;
  posRamp.lastSendMs = now;

  uint32_t elapsed = now - posRamp.startMs;
  int32_t intermediate;
  if (elapsed >= posRamp.durationMs) {
    intermediate = posRamp.targetPos;
    posRamp.active = false;  // 完了。以降は Roller 内部制御が保持
  } else {
    int32_t delta = posRamp.targetPos - posRamp.startPos;
    intermediate  = posRamp.startPos +
                    (int32_t)((int64_t)delta * elapsed / posRamp.durationMs);
  }
  roller::writeI32(roller::REG_POS_SET, intermediate);
}

// POS-REL のジョグ:論理ターゲットを dPos ずつ進めて送る。
// 実測 fbP を毎回基準にすると PID 追従誤差が次回基準に乗って累積していくので、
// 内部状態 posLogicalTarget を基準にする。これで何度押しても理論位置がズレない。
// motor OFF のときは自動で ON にし、その時点の fbP を論理ターゲットの初期値とする。
static void jogPositionRel() {
  if (!st.motorOn) {
    setOutputEnable(true);
    // モーター OFF からの最初のジョグ:現在位置を論理基準として同期
    st.posLogicalTarget = roller::readI32(roller::REG_POS_FB);
  }
  st.posLogicalTarget += st.positionSet;
  startPosRamp(st.posLogicalTarget, st.speedSet);
}

static void sendPositionCommand() {
  // POS-ABS 専用:positionSet を絶対目標として SW ramp 経由で送る
  startPosRamp(st.positionSet, st.speedSet);
}

// テレメトリ読み出し:200ms 毎に 1 個ずつローテーション。
// speed モードは「一発送って終わり」が原則。運転中に I2C 読み出しを
// 多発させると Roller の内部制御に細かい中断を入れ続けて脈動する。
// 200ms 周期(秒間 5 回)なら制御への影響をほぼ無くせる。
// 全 8 項目を一巡するのに約 1.6 秒、UI 表示の遅延としては許容範囲。
static void pollTelemetry() {
  uint32_t now = millis();
  if (now - lastTeleMs < 200) return;
  lastTeleMs = now;
  static uint8_t idx = 0;
  switch (idx) {
    case 0: tele.fbS     = roller::readI32(roller::REG_SPEED_FB); break;
    case 1: tele.fbI     = roller::readI32(roller::REG_CURRENT_FB); break;
    case 2: tele.fbSpdRb = roller::readI32(roller::REG_SPEED_SET); break;
    case 3: tele.fbP     = roller::readI32(roller::REG_POS_FB); break;
    case 4: tele.fbStat  = roller::readU8 (roller::REG_STATUS); break;
    case 5: tele.err     = roller::readU8 (roller::REG_ERROR); break;
    case 6: tele.fbMode  = roller::readU8 (roller::REG_MODE); break;
    case 7: tele.fbVin   = roller::readI32(roller::REG_VIN); break;
  }
  idx = (idx + 1) & 0x7;
}

// 速度モードのみ:setpoint に向けて滑らかに追従
static void updateRamp() {
  if (st.mode != roller::MODE_SPEED || !st.motorOn) return;

  if (!st.rampOn) {
    if (st.speedApplied != st.speedSet) sendSpeedNow(st.speedSet);
    return;
  }

  uint32_t now = millis();
  if (now - lastRampMs < RAMP_INTERVAL_MS) return;
  lastRampMs = now;
  if (st.speedApplied == st.speedSet) return;

  int32_t diff = st.speedSet - st.speedApplied;
  int32_t step = (abs(diff) < RAMP_STEP_PER_TICK)
                     ? diff
                     : (diff > 0 ? RAMP_STEP_PER_TICK : -RAMP_STEP_PER_TICK);
  sendSpeedNow(st.speedApplied + step);
}

// ---- 画面描画(canvas が確保できていればダブルバッファ、ダメなら直接描画) ----
static void drawUi() {
  // M5Canvas と M5GFX は共通の LovyanGFX 基底を持つので参照で抽象化できる
  LovyanGFX& d = canvasReady ? static_cast<LovyanGFX&>(canvas)
                             : static_cast<LovyanGFX&>(M5Cardputer.Display);
  d.fillScreen(TFT_BLACK);
  d.setTextSize(1);
  d.setCursor(2, 2);

  const char* modeName;
  if (st.mode == roller::MODE_SPEED) modeName = "[SPEED]  ";
  else if (st.posRelative)           modeName = "[POS-REL]";
  else                               modeName = "[POS-ABS]";

  d.setTextColor(TFT_CYAN, TFT_BLACK);
  d.printf("R%s 0x%02X %c %s\n",
           ROLLER_VARIANT_LABEL, roller::ADDR,
           stateDirty ? '*' : ' ', modeName);

  d.setTextColor(st.motorOn ? TFT_GREEN : TFT_RED, TFT_BLACK);
  d.printf("Motor:%s  ", st.motorOn ? "ON " : "OFF");
  d.setTextColor(st.rampOn ? TFT_YELLOW : TFT_DARKGREY, TFT_BLACK);
  d.printf("Ramp:%s\n", st.rampOn ? "ON " : "off");

  d.setTextColor(TFT_WHITE, TFT_BLACK);
  if (st.mode == roller::MODE_SPEED) {
    d.printf("Set : %+8.2f rpm\n", st.speedSet / 100.0f);
    d.printf("Out : %+8.2f rpm\n", st.speedApplied / 100.0f);
    // PID (raw を表示):脈動チューニング用
    d.setTextColor(g_userTunedSpeedPid ? TFT_YELLOW : TFT_LIGHTGREY, TFT_BLACK);
    d.printf("Kp=%ld Ki=%ld Kd=%ld\n",
             (long)st.speedKpRaw, (long)st.speedKiRaw, (long)st.speedKdRaw);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
  } else if (st.posRelative) {
    d.printf("dPos:%+8.2f deg\n",  st.positionSet      / 100.0f);
    d.printf("Tgt :%+8.2f deg\n",  st.posLogicalTarget / 100.0f);
    d.printf("Spd :%8.2f rpm\n",   abs(st.speedSet)    / 100.0f);
  } else {
    d.printf("Pos : %+8.2f deg\n", st.positionSet / 100.0f);
    d.printf("Spd : %8.2f rpm\n",  abs(st.speedSet) / 100.0f);
  }

  // テレメトリは pollTelemetry() のキャッシュを参照(drawUi 中で I2C しない)
  d.setTextColor(TFT_MAGENTA, TFT_BLACK);
  d.printf("md=%u st=%u er=%u Vin=%.1f\n",
           tele.fbMode, tele.fbStat, tele.err, tele.fbVin / 100.0f);

  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.printf("setRb:%+7.2f rpm\n", tele.fbSpdRb / 100.0f);
  d.printf("Imax:%4dmA fbI:%5.0f\n", (int)st.maxCurrent, tele.fbI / 100.0f);

  d.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  d.printf("fbV:%+7.2f rpm\n", tele.fbS / 100.0f);
  d.printf("fbP:%+8.2f deg\n", tele.fbP / 100.0f);

  d.setTextColor(TFT_DARKGREY, TFT_BLACK);
  if (st.mode == roller::MODE_POSITION && st.posRelative) {
    d.println("SPC:JOG+dPos TAB:mode");
  } else {
    d.println("SPC:on TAB:mode R:rmp");
  }
  d.println("o/p:Imax Z:0 X:rev");
  if (st.mode == roller::MODE_SPEED) {
    d.println("a/d:+-1 ,//:+-5 rpm");
    d.println("q/e:+-10 u/i:Kp");
    d.println("h/j:Ki  n/m:Kd");
  } else if (st.posRelative) {
    d.println("a/d:dPos+-10 deg");
    d.println("q/e:+-90 ;/.:+-1");
    d.println(",//:Spd+-5 rpm");
  } else {
    d.println("a/d:+-10 ;/.:+-1 deg");
    d.println("q/e:+-90  ENT:go");
    d.println(",//:Spd+-5 rpm");
  }

  // 完成したフレームを一発で転送(これでちらつかない)
  if (canvasReady) canvas.pushSprite(&M5Cardputer.Display, 0, 0);
}

// ---- キー入力 ----
static void onChar(char c) {
  switch (c) {
    case 'r': case 'R':
      st.rampOn = !st.rampOn;
      markDirty();
      break;
    case 'z': case 'Z':
      if (st.mode == roller::MODE_SPEED) {
        st.speedSet = 0;
        sendSpeedNow(0);
      } else {
        st.positionSet = 0;
      }
      markDirty();
      break;
    case 'x': case 'X':
      if (st.mode == roller::MODE_SPEED) st.speedSet  = -st.speedSet;
      else                                st.positionSet = -st.positionSet;
      markDirty();
      break;
    case 'a': case 'A':
      if (st.mode == roller::MODE_SPEED) st.speedSet  -= 100;   // -1 rpm
      else                                st.positionSet -= 1000;  // -10 deg
      markDirty();
      break;
    case 'd': case 'D':
      if (st.mode == roller::MODE_SPEED) st.speedSet  += 100;
      else                                st.positionSet += 1000;
      markDirty();
      break;
    case 'q': case 'Q':
      if (st.mode == roller::MODE_SPEED) st.speedSet  -= 1000;  // -10 rpm
      else                                st.positionSet -= 9000;  // -90 deg
      markDirty();
      break;
    case 'e': case 'E':
      if (st.mode == roller::MODE_SPEED) st.speedSet  += 1000;
      else                                st.positionSet += 9000;
      markDirty();
      break;
    case 's': case 'S':
      if (st.mode == roller::MODE_POSITION) {
        st.posSpeedLimit -= 1000;
        if (st.posSpeedLimit < 100) st.posSpeedLimit = 100;
        markDirty();
      }
      break;
    case 'w': case 'W':
      if (st.mode == roller::MODE_POSITION) {
        st.posSpeedLimit += 1000;
        markDirty();
      }
      break;
    case 'o': case 'O':
      st.maxCurrent -= 100;
      if (st.maxCurrent < 100) st.maxCurrent = 100;
      applyMaxCurrent();
      markDirty();
      break;
    case 'p': case 'P':
      st.maxCurrent += 100;
      if (st.maxCurrent > 3000) st.maxCurrent = 3000;
      applyMaxCurrent();
      markDirty();
      break;
    // 追加キー(モード非依存。常に各 setpoint を編集できる)
    case ',':                                   // 速度 -5 rpm
      st.speedSet -= 500;
      markDirty();
      break;
    case '/':                                   // 速度 +5 rpm
      st.speedSet += 500;
      markDirty();
      break;
    case ';': case '+':                         // 角度 +1 deg (細かい調整)
      st.positionSet += 100;
      markDirty();
      break;
    case '.':                                   // 角度 -1 deg (細かい調整)
      st.positionSet -= 100;
      markDirty();
      break;

    // ---- Speed PID 調整(SPEED モード時の脈動が PID 起因の場合に試す) ----
    // raw step:
    //   Kp: ±100  ⇔ ±0.001
    //   Ki: ±50   ⇔ ±0.000005
    //   Kd: ±10   ⇔ ±0.0001
    case 'u': case 'U':
      st.speedKpRaw -= 100;
      if (st.speedKpRaw < 0) st.speedKpRaw = 0;
      g_userTunedSpeedPid = true;
      applySpeedPID();
      markDirty();
      break;
    case 'i': case 'I':
      st.speedKpRaw += 100;
      g_userTunedSpeedPid = true;
      applySpeedPID();
      markDirty();
      break;
    case 'h': case 'H':
      st.speedKiRaw -= 50;
      if (st.speedKiRaw < 0) st.speedKiRaw = 0;
      g_userTunedSpeedPid = true;
      applySpeedPID();
      markDirty();
      break;
    case 'j': case 'J':
      st.speedKiRaw += 50;
      g_userTunedSpeedPid = true;
      applySpeedPID();
      markDirty();
      break;
    case 'n': case 'N':
      st.speedKdRaw -= 10;
      if (st.speedKdRaw < 0) st.speedKdRaw = 0;
      g_userTunedSpeedPid = true;
      applySpeedPID();
      markDirty();
      break;
    case 'm': case 'M':
      st.speedKdRaw += 10;
      g_userTunedSpeedPid = true;
      applySpeedPID();
      markDirty();
      break;

    default:
      break;
  }
}

static void handleKeys() {
  if (!M5Cardputer.Keyboard.isChange()) return;
  if (!M5Cardputer.Keyboard.isPressed()) return;

  auto status = M5Cardputer.Keyboard.keysState();

  if (status.tab) {
    // SPEED → POS-ABS → POS-REL → SPEED
    if (st.mode == roller::MODE_SPEED) {
      setMode(roller::MODE_POSITION);
      st.posRelative = false;
    } else if (st.mode == roller::MODE_POSITION && !st.posRelative) {
      // ハードウェアモードは POSITION のままで rel フラグだけ変える
      st.posRelative = true;
    } else {
      setMode(roller::MODE_SPEED);
      st.posRelative = false;
    }
    markDirty();
  }
  if (status.space) {
    if (st.mode == roller::MODE_POSITION && st.posRelative) {
      // POS-REL: SPACE は「論理ターゲット += dPos」のジョグ
      jogPositionRel();
    } else {
      // SPEED / POS-ABS: モーター ON/OFF トグル
      setOutputEnable(!st.motorOn);
    }
  }
  if (status.enter && st.mode == roller::MODE_POSITION) {
    if (st.posRelative) {
      jogPositionRel();          // ENTER も SPACE と同じく再ジョグ
    } else {
      sendPositionCommand();     // POS-ABS:絶対位置を送る
    }
  }
  for (auto c : status.word) {
    if (c == ' ') continue;  // space は status.space で扱う
    onChar(c);
  }
}

// ---- セットアップ / メインループ ----
void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  M5Cardputer.Display.setRotation(1);
  M5Cardputer.Display.setTextSize(1);

  // 起動ログ(クラッシュ調査用)
  Serial.begin(115200);
  delay(100);
  Serial.println("[boot] M5Cardputer initialized");

  // オフスクリーンキャンバス作成(ちらつき防止)
  // PSRAM 非搭載なので明示的に内蔵 SRAM 確保、Display と同じ 16bit (RGB565)。
  // 親は持たせず、pushSprite() で転送先を明示する(下の drawUi 参照)。
  canvas.setPsram(false);
  canvas.setColorDepth(16);
  void* p = canvas.createSprite(M5Cardputer.Display.width(),
                                M5Cardputer.Display.height());
  canvasReady = (p != nullptr);
  Serial.printf("[boot] canvas %s (%dx%d)\n",
                canvasReady ? "OK" : "FAILED",
                M5Cardputer.Display.width(),
                M5Cardputer.Display.height());
  if (canvasReady) {
    canvas.setTextSize(1);
  }

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  delay(50);

  // 前回の設定値を NVS から復元(モーターは安全のため必ず OFF で起動)
  loadSettings();

  // Roller の初期化:参考ドライバ initialize_for_speed_control パターン
  //   出力 OFF → モード設定 → 最大電流 → 速度目標を 0
  // ストール保護はデフォルトで OFF にしておく(動き出しでの誤検出回避)。
  roller::writeU8(roller::REG_OUTPUT_EN, 0);
  delay(5);
  roller::writeU8(roller::REG_STALL_PROTECT, 0);
  delay(5);
  roller::writeU8(roller::REG_RESET_STALLED, 1);  // 前回ストール状態を確実にクリア
  delay(5);
  roller::writeU8(roller::REG_MODE, st.mode);
  delay(5);
  applyMaxCurrent();
  delay(5);
  // Speed PID:ユーザーが過去に調整していれば適用、そうでなければ工場値を読み込み
  if (g_userTunedSpeedPid) {
    applySpeedPID();
  } else {
    readSpeedPID();
  }
  delay(5);
  roller::writeI32(roller::REG_SPEED_SET, 0);
  roller::writeI32(roller::REG_POS_SET,   st.positionSet);
  st.motorOn      = false;
  st.speedApplied = 0;

  uint8_t fw = roller::readU8(roller::REG_FIRMWARE_VERSION);
  Serial.printf("[boot] Roller%s @0x%02X fw=%u mode=%u Vin=%.2fV\n",
                ROLLER_VARIANT_LABEL, roller::ADDR, fw,
                roller::readU8(roller::REG_MODE),
                roller::readI32(roller::REG_VIN) / 100.0f);

  // 初期化で dirty を立てないようにクリア
  stateDirty = false;

  drawUi();
}

void loop() {
  M5Cardputer.update();
  handleKeys();
  updateRamp();
  updatePosRamp();
  pollTelemetry();
  maybeFlushSettings();

  uint32_t now = millis();
  if (now - lastUiMs > 200) {
    lastUiMs = now;
    drawUi();
  }
}
