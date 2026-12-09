# shoot_belt

ROS 2パッケージです。CAN送受信とシーケンスを3ノードに分離し、ジョイスティック入力用のテストAction Clientを別ノードにしています。STM32側ファームウェア、hon26_can、ros2_socketcanのソースコードは変更していません。

## ノード構成

```text
Action / stop / emergency-stop
            |
            v
+----------------------------+
| shoot_belt_sequence        |
| Action、状態遷移、停止 |
+----------------------------+
        | command topic
        v
+----------------------------+        +---------------------------+
| shoot_belt_can_tx          |------->| /can_tx                   |
| command -> CAN frame       |        +---------------------------+
+----------------------------+                    |
                                                   v
                                              ros2_socketcan
                                                   |
                                                  CAN
                                                   |
+----------------------------+                    |
| shoot_belt_can_rx          |<-------| /can_rx                   |
| CAN frame -> feedback      |        +---------------------------+
+----------------------------+
        |
        v
typed feedback topics
        |
        +----> shoot_belt_sequence
```

### ノードと入出力

| ノード | 入力 | 出力 | 責務 |
|---|---|---|---|
| shoot_belt_sequence | Action、停止要求、フィードバック | 内部コマンド、受付状態 | シーケンス、状態遷移、原点初期化、安全処理 |
| shoot_belt_joy_test | /joy、/shoot_belt/operation_state | /shoot_belt/execute Action | ボタン入力の立ち上がり検出とAction送信 |
| shoot_belt_can_rx | /can_rx | 位置、速度、モード、フィードバック異常 | CAN受信フレームの検証とデコード |
| shoot_belt_can_tx | 内部コマンド | /can_tx | コマンドをCANフレームへ変換して送信トピックへ出力 |

## トピック

| トピック | 型 | 用途 |
|---|---|---|
| /can_tx | can_msgs/msg/Frame | 送信するCANフレーム |
| /can_rx | can_msgs/msg/Frame | 受信するCANフレーム |
| /shoot_belt/can_tx_command | shoot_belt/msg/ShootBeltCommand | シーケンスからCAN TXノードへの順序付きコマンド |
| /shoot_belt/feedback/position | std_msgs/msg/Float32 | 現在位置 (符号付き mm) |
| /shoot_belt/feedback/velocity | std_msgs/msg/Float32 | モーター速度 (rad/s) |
| /shoot_belt/feedback/control_mode | std_msgs/msg/UInt8 | 現在の制御モード |
| /shoot_belt/feedback/fault | std_msgs/msg/String | CAN RX側で発見した不正フィードバックやCANエラーフレーム |
| /shoot_belt/operation_state | std_msgs/msg/UInt8 | 0=ERROR、1=RUNNING、2=READY、3=CANCELLED、4=RESETTING、5=RESET_FAILED、6=RESET_REQUIRED。100 ms周期、transient-local |
| /joy | sensor_msgs/msg/Joy | joy_nodeから受信するジョイスティック入力 |
| /shoot_belt/stop | std_msgs/msg/Empty | 専用停止要求。ブレーキモード3と0 Aを指令 |
| /shoot_belt/emergency_stop | std_msgs/msg/Bool | 非常停止状態入力。trueで停止、falseで入力解除。解除後も異常ラッチは維持 |
| /shoot_belt/execute | sequence_interfaces/action/Sequence | 射出シーケンス |

内部コマンドは単一トピックで送るため、モード・位置・電流の指令順序を維持します。

## サービス

| サービス | 型 | 用途 |
|---|---|---|
| /shoot_belt/manual_current | shoot_belt/srv/ManualCurrent | 次回の射出に使用する電流設定値の変更（モーター指令は送らない） |
| /shoot_belt/reset_origin | std_srvs/srv/Trigger | RESET_REQUIRED/CANCELLED/ERROR/RESET_FAILEDから手動原点初期化を実行 |

## 電流設定 GUI

target_guiの /shoot_belt/manual_current サービスは、射出に使用する設定値を更新するだけです。「高」「中」「低」ボタンはmanual_bucket_1_current_a、manual_bucket_2_current_a、manual_bucket_3_current_a、「移動」ボタンはmanual_move_current_a（shoot_belt/config/shoot_belt.yaml）の値を設定し、UP/DOWNは設定値を増減します。このサービスは制御モードを切り替えず、電流指令やCANフレームを送信しません。

現在の電流設定値は /shoot_belt/manual_current_state (std_msgs/msg/Float32) で通知します。Actionを受理した時点の設定値をそのアクション中は固定し、アクション中にGUIで変更した値は次回以降のアクションに使用します。

/shoot_belt/operation_state (std_msgs/msg/UInt8) はshoot_beltが一元管理し、100 ms周期で通知します。状態コードは0=ERROR、1=RUNNING、2=READY、3=CANCELLED、4=RESETTING、5=RESET_FAILED、6=RESET_REQUIREDです。READY以外ではAction Goalを受け付けません。Action正常終了時だけREADYに戻り、CANCEL/STOPではCANCELLED、非常停止・フィードバック異常・その他のAction失敗ではERRORになります。RESET_REQUIRED、CANCELLED、ERROR、RESET_FAILEDから手動RESETを要求でき、RESET処理中はRESETTINGを維持します。原点初期化と安全確認がすべて成功した場合だけREADY、失敗時はRESET_FAILEDになります。異常状態はフィードバックが回復しただけでは解除されず、手動RESETが必要です。

## ジョイスティックによるAction送信

shoot_belt_joy_testは /joy (sensor_msgs/msg/Joy) を購読します。buttons[0] の押下立ち上がり（0→1）を1回検出し、/shoot_belt/execute (sequence_interfaces/action/Sequence) にoperation=1 (OPERATION_FULL_CYCLE) のGoalを送信します。実機用のshoot_belt Action Serverを使用します。

送信前に /shoot_belt/operation_state が2=READYであることを確認します。ERROR、RUNNING、CANCELLED、RESETTING、RESET_FAILED、RESET_REQUIRED、状態未受信の場合は送信しません。初回Joyメッセージはボタン状態の初期化に使用するため、ボタンを押したまま起動した場合は、一度離してから押してください。Actionの応答待ち・実行中に追加のGoalは送りません。/shoot_belt/execute が起動していない場合も送信しません。

shoot_belt.launch.pyでテストクライアントも起動します。ジョイスティックドライバーは別ターミナルから起動してください。

ros2 run joy joy_node

## CANプロトコル

| ID | 方向 | 内容 | DLC / encoding |
|---|---|---|---|
| 0x100 | 送信 | 目標電流 A | 4 bytes, float32 little-endian |
| 0x120 | 送信 | 目標位置 mm (符号付き) | 4 bytes, float32 little-endian |
| 0x130 | 送信 | 制御モード (0=current, 1=velocity, 2=position, 3=brake) | 1 byte |
| 0x140 | 送信 | 手動RESET時の原点リセット指令 (true = 現在位置を0 mmにリセット) | 1 byte, 0x01 |
| 0x210 | 受信 | モーター速度 [rad/s] | 4 bytes, float32 little-endian (要・基板仕様照合) |
| 0x220 | 受信 | 現在位置 mm (符号付き、直近の原点リセット基準) | 4 bytes, float32 little-endian |
| 0x230 | 受信 | 現在の制御モード | 1 byte |

## 原点初期化と通常シーケンス

ノード起動時には原点初期化を自動実行しません。起動直後はRESET_REQUIREDとし、電流指令0 A・ブレーキモード3を周期的に送信します。位置フィードバックを受信できてもREADYには遷移せず、手動RESETが成功するまで/shoot_belt/executeを受け付けません。

/shoot_belt/reset_origin (std_srvs/srv/Trigger)から手動初期化を要求します。現行target_guiは状態値6=RESET_REQUIREDに未対応のため、この状態からはGUIのRESETボタンではなくROS 2サービスを直接呼び出してください。RESETはRESET_REQUIRED、CANCELLED、ERROR、RESET_FAILEDから受け付け、Action実行中・非常停止中・RESET処理中は拒否します。初期化では位置・モードのフィードバック、ブレーキモードへの切り替え、速度停止を確認してから0x140に0x01を送信します。リセット後の位置フィードバックが0 mm付近で安定し、位置制御モードで0 mmを保持し、最終安全確認が成功した場合だけREADYになります。初期化失敗・停止要求・非常停止・フィードバック異常時はブレーキモード3と0 Aを維持し、再度の手動RESETが必要です。原点はRESETを実行した時点の物理的位置に設定され、機構を物理的に移動させる原点探索は行いません。

通常のシーケンス:

1. 現在位置・制御モードのフィードバックが新鮮か確認し、加速開始位置を保存。
2. 電流指令を0 Aにして電流制御モード0へ切り替え、モードフィードバックを確認。
3. YAML指定の一定電流で加速し、開始位置からの移動距離が max_acceleration_distance_mm に達するまで加速。
4. 電流指令を0 Aにしてブレーキモード3へ切り替え、速度ID 0x210がしきい値以下で安定するまで待つ。速度が更新されない場合は異常、最大待機時間を超えた場合は異常終了。
5. ブレーキ完了後の最新位置フィードバックを取得し、現在位置以上となる最小の origin_return_interval_mm の整数倍を目標位置として計算する。目標位置はそのAction中は固定する。
6. 計算した目標位置を送信し、位置制御モード2に切り替える。
7. 計算した目標位置への到達と位置の安定を確認し、その位置を位置制御モード2で保持してActionを正常終了する。シーケンス正常完了時には原点リセットを行わず、位置座標を維持する。

目標位置は ceil(現在位置 / origin_return_interval_mm) * origin_return_interval_mm で計算します。例えば間隔が1125 mmの場合、現在位置1125 mmなら1125 mm、1126 mmなら2250 mmを目標にします。CAN ID 0x140による原点リセットは、 `/shoot_belt/reset_origin` サービスによる初期化時に実行し、通常シーケンス完了時には送信しません。原点リセットは、リセット要求より後に受信した位置フィードバックが0 mm付近で安定したことを確認します。origin_reset_timeout_sec 内に確認できなければ初期化を失敗とし、Actionを受け付けません。

ブレーキ終了判定には、速度しきい値 brake_velocity_threshold_rad_s、安定時間 brake_velocity_stable_time_sec、最大待機時間 brake_timeout_sec、速度フィードバックの更新監視 velocity_feedback_timeout_sec を使います。brake_wait_sec は停止要求・異常時にブレーキ指令を繰り返す有限時間として残し、通常シーケンスの停止判定には使用しません。

専用停止トピック、非常停止入力、Action cancel、フィードバック異常、タイムアウトは通常の原点復帰を中止し、原点リセット指令を新たに送信せず、ブレーキモードと0 A指令でActionを失敗またはキャンセル終了します。停止・異常後は状態をラッチし、フィードバックが回復しただけではREADYに戻りません。原因を取り除いた後、手動RESETを成功させる必要があります。ノード終了時にもROS shutdown前のコールバックからブレーキモードと0 Aを送信します。

## ビルド

```bash
cd /home/miquiteru/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to shoot_belt --symlink-install
source install/setup.bash
```

## 起動

まず `ros2_socketcan` を別ターミナルで起動します。

送信側:

```bash
ros2 launch ros2_socketcan socket_can_sender.launch.py interface:=can0 to_can_bus_topic:=/can_tx
```

受信側:

```bash
ros2 launch ros2_socketcan socket_can_receiver.launch.py interface:=can0 from_can_bus_topic:=/can_rx
```

3ノードを起動:

```bash
ros2 launch shoot_belt shoot_belt.launch.py
```

Actionを実行:

```bash
ros2 action send_goal /shoot_belt/execute sequence_interfaces/action/Sequence "{operation: 1}"
```

停止要求（GUIの「ブレーキ」ボタンも同じトピックを使用）:

```bash
ros2 topic pub --once /shoot_belt/stop std_msgs/msg/Empty "{}"
```

手動原点初期化:

```bash
ros2 service call /shoot_belt/reset_origin std_srvs/srv/Trigger "{}"
```

非常停止状態入力 (trueでブレーキ指令):

```bash
ros2 topic pub --once /shoot_belt/emergency_stop std_msgs/msg/Bool "{data: true}"
```
