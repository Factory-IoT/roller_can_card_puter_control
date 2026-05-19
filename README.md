# roller_can_card_puter_control

M5Stack **Cardputer** から **M5 Roller (CAN / 485) ユニット**を **I2C** で制御するファームウェア。

## 機能

- **SPEED モード**:符号付き速度指令(正転 / 逆転)、ソフトウェア ramp による滑らかな加減速
- **POS-ABS モード**:絶対角度を指定して目標位置へ移動
- **POS-REL モード**:`SPACE` を押すたびに **論理ターゲット += dPos** でジョグ(誤差累積なし)
- **速度共有**:`speedSet` を全モードで共有。位置モードでは SW 補間で速度上限として動作
- **電流上限 (Imax)** のランタイム調整
- **Speed PID チューニング**(Kp / Ki / Kd を画面で見ながら微調整可能)
- 設定値の **NVS 自動保存**(操作後 2 秒の debounce)
- ちらつき防止の **ダブルバッファ描画**
- I2C テレメトリ読み出しを 200ms 1 項目のラウンドロビン化 → モーター制御を妨害しない

ユニット切替は [platformio.ini](platformio.ini) の `build_flags` でマクロ変更:

```ini
build_flags =
    -DROLLER_VARIANT_CAN   ; RollerCAN(現在のデフォルト)
;   -DROLLER_VARIANT_485   ; Roller485
```

両ユニットとも内部 MCU は共通で、I2C モードの register map・既定アドレス (`0x64`) は同一です。

---

## ハードウェア構成

| 役割 | 機器 |
|---|---|
| コントローラ | M5Stack Cardputer (ESP32-S3) |
| モーター制御 | M5 Roller (CAN または 485) Unit(**I2C モードに設定**) |
| 接続 | Grove ケーブル(Cardputer Grove ↔ Roller Grove) |
| 電源 | USB-C + モーター用 DC IN(7〜24V 推奨) |

### 配線(Cardputer Grove ポート)

| Grove | 信号 | Cardputer GPIO |
|---|---|---|
| 黄 | SCL | GPIO1 |
| 白 | SDA | GPIO2 |
| 赤 | 5V | 5V |
| 黒 | GND | GND |

> Roller 本体ボタンで通信モードを **I2C** に切り替えてから接続してください。デフォルト I2C アドレスは `0x64`。

---

## ビルド / 書き込み(PlatformIO)

```bash
pio run -e cardputer -t upload
pio device monitor
```

`platformio.ini` の `lib_deps` で `M5Cardputer` / `M5Unified` を自動取得します。Cardputer 内蔵の StampS3 は PSRAM 非搭載 (ESP32-S3FN8) なので、`board_build.arduino.memory_type = qio_qspi` を指定して PSRAM 初期化を回避しています。

---

## 操作キー一覧

### 共通(全モード)

| キー | 動作 |
|---|---|
| `TAB` | モード切替 **SPEED → POS-ABS → POS-REL → SPEED** |
| `R` | ramp(ソフトウェア加減速)ON / OFF |
| `Z` | setpoint を 0(SPEED は即停止) |
| `X` | setpoint 符号反転 |
| `o` / `p` | Imax(電流上限) **±100 mA** |

### SPACE / ENTER の挙動はモードで違う

| モード | `SPACE` | `ENTER` |
|---|---|---|
| SPEED   | モーター ON / OFF トグル | — |
| POS-ABS | モーター ON / OFF トグル | `Pos` を絶対目標として送信 |
| POS-REL | **論理ターゲット += dPos** でジョグ(motor OFF なら自動 ON) | SPACE と同等(再ジョグ) |

### 速度系(SPEED モードの目標 / 位置モードの速度上限として共有)

| キー | 動作 |
|---|---|
| `a` / `d` | 速度 **±1 rpm**(小ステップ) |
| `q` / `e` | 速度 **±10 rpm**(大ステップ) |
| `,` / `/` | 速度 **±5 rpm**(中ステップ) |

### 角度系(POS-ABS / POS-REL)

| キー | 動作 |
|---|---|
| `a` / `d` | 角度 **±10 deg** |
| `q` / `e` | 角度 **±90 deg** |
| `;` / `.` | 角度 **±1 deg**(細かい調整) |

### Speed PID チューニング(SPEED モードの脈動対策)

工場値で運用される間は灰色表示、ユーザーが調整したら黄色表示に変わります。

| キー | 動作 | raw step | 実数換算 |
|---|---|---|---|
| `u` / `i` | Kp ± | 100 | ±0.001 |
| `h` / `j` | Ki ± | 50  | ±0.000005 |
| `n` / `m` | Kd ± | 10  | ±0.0001 |

---

## 画面表示

```
RCAN 0x64 * [SPEED]      ← 機種 / I2C addr / '*' は未保存マーク / モード
md=1 st=1 er=0 Vin=12.0  ← Roller の mode / status / error / 電源電圧
setRb: +10.00 rpm        ← Roller 側の速度目標(読み戻し)
Imax:1000mA fbI:  250    ← 電流上限 / 実電流
Set : +10.00 rpm         ← ユーザーが指定した速度目標
Out : +10.00 rpm         ← ramp 中の現在出力値
Kp=500 Ki=1000 Kd=0      ← Speed PID(黄色=ユーザー調整済)
fbV: +10.00 rpm          ← 実速度
fbP: +123.45 deg         ← 実位置
[help]
```

POS-REL モードでは `Set/Out` の代わりに以下が出ます:
```
dPos:+30.00 deg          ← 1 回のジョグ量(SPACE で進む量)
Tgt :+90.00 deg          ← 論理ターゲット(累積)
Spd :10.00 rpm           ← speedSet を上限速度として使用
```

---

## SPEED モードの ramp(ソフトウェア加減速)

- 50ms 周期で 0.25 rpm ずつ加減速 → **5 rpm/sec** の加速度
- 目標到達後は I2C 書き込みゼロ(fire-and-forget)
- `R` キーで ON/OFF

---

## 位置モードの SW 速度制御

Roller の I2C プロトコルには **位置モード用の最大速度レジスタが無い**(PDF 仕様書で確認済み)ため、ソフトウェアで実装しています:

- `speedSet ≠ 0` のときは、目標位置までを `所要時間 = 距離 / speedSet` で線形補間し、**50ms 周期で中間位置を送信**
- `speedSet = 0` のときは目標位置を 1 回だけ送り、Roller 内部既定速度で一気に動かす
- ramp 完了後は Roller 内部 PID が目標を保持

| speedSet | 90° 移動の所要時間 |
|---|---|
| 1 rpm  | 15 秒 |
| 10 rpm | 1.5 秒 |
| 30 rpm | 0.5 秒 |

---

## POS-REL の論理ターゲット

POS-REL は **論理ターゲット (`posLogicalTarget`) を内部で保持** し、`SPACE` のたびに `posLogicalTarget += dPos` で進めます。実測位置 `fbP` を基準にしないので、PID の追従誤差が **次回基準に積算しません**。

| 操作 | `posLogicalTarget` | 実測 `fbP` |
|---|---|---|
| 起動直後 | 0(未同期) | 0 |
| SPACE 1 回目(motor 自動 ON) | 同期(=0) → +30 = **30** | ~29.97 |
| SPACE 2 回目 | 30 + 30 = **60** | ~59.94 |
| SPACE 3 回目 | 60 + 30 = **90** | ~89.91 |

論理ターゲットのリセットタイミング:
- `TAB` で他モードに切替(motor OFF され、次回 SPACE で再同期)
- モーター OFF → ON 遷移時に `fbP` を取り込んで再同期
- 電源 OFF/ON

---

## 設定値の不揮発保存

ESP32 内蔵 **NVS (Preferences)** に以下を保存:

| キー | 内容 |
|---|---|
| `mode` | モード(SPEED / POSITION) |
| `rel`  | POS-REL フラグ |
| `ramp` | ramp ON/OFF |
| `spd`  | speedSet (0.01 rpm) |
| `pos`  | positionSet (0.01 deg) |
| `vmax` | posSpeedLimit (legacy、未使用) |
| `imax` | maxCurrent (mA) |
| `skp` / `ski` / `skd` | Speed PID(ユーザー調整時のみ) |

- 値変更後 **2 秒間** 操作がないと自動書き込み(debounce)
- 画面右上の `*` が未保存マーク
- **`motorOn` は保存しない**。起動時は必ずモーター OFF

---

## 起動時の動作

1. M5Cardputer 初期化、キャンバス生成(ダブルバッファ用、内蔵 SRAM)
2. I2C 起動(SDA=2, SCL=1, 400kHz)
3. NVS から設定値を復元
4. Roller を出力 OFF → ストール保護 OFF → モード設定 → Imax 適用 → PID 適用(ユーザー調整値があれば)
5. シリアルに `[boot] RollerCAN @0x64 fw=... mode=... Vin=12.00V` を出力

---

## Speed PID チューニング手順(脈動対策)

工場 PID で SPEED モードが脈動する場合の調整例:

1. SPEED モードに入り、`Set` を例えば +10 rpm にして SPACE で ON
2. 画面下の `Kp=xxx Ki=xxx Kd=xxx` をメモ(工場値、灰色表示)
3. 脈動するなら **まず Ki を下げる**(`h` 連打)。Ki が大きすぎると低周波振動が出やすい
4. それでも止まらないなら **Kp を下げる**(`u` 連打)
5. 整定が遅い場合は **Kd を少し入れる**(`m` 数回)
6. 決まった値は自動で NVS 保存される(以後の起動で自動適用、黄色表示に)
7. 元に戻したい場合は ESP32 を完全消去するか、コードで `prefs.clear()`

---

## 設計上の注意 / ハマりどころ

- **電流の単位は `mA × 100`**。直 mA で書くと実効上限が 1/100 になりモーターが回らない。`applyMaxCurrent()` で × 100 換算済。
- **位置モードでは Speed Setting (0x40) は無視される firmware が多い**。SW 補間で速度制御している。
- ストール保護 (`REG_STALL_PROTECT = 0x0F`) は **OFF** で初期化(初動の誤検出を回避)。
- Cardputer の StampS3 は **PSRAM 非搭載**(`-DBOARD_HAS_PSRAM` を入れるとブート時クラッシュ)。
- canvas は **静的初期化順序の罠**を避けるため親無しで生成し、`pushSprite(&Display, x, y)` で転送先を明示している。

---

## 参考

- [M5 RollerCAN ドキュメント](https://docs.m5stack.com/en/guide/motor_ctl/rollercan/rollercan)
- [M5 Roller485 ドキュメント](https://docs.m5stack.com/en/guide/motor_ctl/roller485/roller485)
- [Unit-RollerCAN I2C Protocol PDF](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/products/unit/Unit-RollerCAN%20Lite/ROLLERCAN_I2C%E5%8D%8F%E8%AE%AE_V2_20241011.pdf)
- 参考実装(Raspi 側ドライバ): [airpocket-soundman/stacking-cup-inspection](https://github.com/airpocket-soundman/stacking-cup-inspection/blob/main/system/raspi/app/services/roller_i2c_driver.py)
