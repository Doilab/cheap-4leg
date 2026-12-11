# cheap-4leg

チープ４足ロボットのプログラム

## プログラム

* ArduinoIDE/cheap1 --- シンプルなプログラム．WiFi不使用
* ArduinoIDE/CheapBrowser --- WiFi経由でブラウザでコントロールできる．シリアルインターフェースもある
* PlatformIO/ --- PlatformIOでのソースコード

## ブラウザでの使い方

* SSIDに接続　"M5Atom_Robot_test"など．
* パスワード入力
* 192.168.4.1をブラウザで開くと以下の操縦画面が開く．

<img src="screenshot.png">

## シリアルインターフェースでの使い方

* シリアルモニタ等で115200bpsで接続
* w+回数で間歇クロールを回数周期だけ実行
* （cheap1の場合　wキー+Enter1回で間歇クロール待機状態， ここで何かキーを押すと歩行開始）
* b+回数で間歇クロール後退
* 1 + Enter で PWMテスト
* 2 + Enter  で サーボ角テスト
* 3 + Enter  で Leg角配列テスト
* 4 + Enter  で 脚座標系で逆運動学テスト
* 5 + Enter  で 胴体座標系で逆運動学テスト

## Serial Console Commands

Type a command in the serial monitor and press Enter.

### Basic

| Command | Action |
| --- | --- |
| `0` | Free all servos (limp) |
| `h` | Bow ("Hello") |
| `t` | Trot, one cycle, turning left |

### Walking

Add a number for repetitions, e.g. `w3` = 3 cycles. Without a number the robot only moves to the start pose.

| Command | Action |
| --- | --- |
| `w[n]` | Walk forward (intermittent crawl) |
| `b[n]` | Walk backward |
| `q[n]` | Walk sideways |
| `e[n]` | Walk sideways in the opposite direction |

### Kicks

| Command | Action |
| --- | --- |
| `n` | Kick left-right |
| `j` | Kick front-left |
| `k` | Kick front-right |
| `l` | Kick right-left |
| `z` | New kick left-right |
| `u` | New kick front-left |
| `i` | New kick front-right |
| `o` | New kick right-left |

`n`, `j`, `k` and `l` return to the home pose afterwards. The new kicks (`z`, `u`, `i`, `o`) handle their own return.

### Diagnostics

These run directly in the main loop and have their own sub-prompt. Enter `q` to leave.

| Command | Action |
| --- | --- |
| `1` | Raw PWM test |
| `2` | Servo angle test |
| `3` | Leg angle presets |
| `4` | Inverse kinematics in leg coordinates |
| `5` | Inverse kinematics in body coordinates |
| `6` | Manual movement editor (edit all joint angles) |

### Other

Any unknown input resets the robot to its initial pose.
