# FFヒーター親機 仕様台帳

## 周期運転追加（firmware v29 / HTML v32）

| 確定仕様 | 実装・確認箇所 | 状態 |
| --- | --- | --- |
| 温度制御／周期運転 | `Settings::operationMode`、`Controller::activeMode_` | 実装済み・単体テスト済み |
| サイクル25～180分、5分刻み | `validPeriodicSettings()`、HTML `setCycle` | 実装済み・上下限テスト済み |
| 稼働15分以上、5分刻み、停止10分以上 | `validPeriodicSettings()`、HTML `setPeriodicOn` | 実装済み・不正値テスト済み |
| 初期30分周期・15分稼働 | `Settings` の初期値、NVS未保存時の復元 | 実装済み |
| ON指令時刻から稼働時間を計測 | `onCommandStartedAt_`、`periodicOnStartedAt_` | 実装済み・millis()オーバーフローテスト済み |
| 点火確認を周期運転では省略 | `HeaterState::PERIODIC_ON` | 実装済み。画面表示も燃焼確認と分離 |
| 冷却待機を停止時間より優先 | `tickPeriodic()` の `cooldownActive()` 判定 | 実装済み・テスト済み |
| 子機なし・BLE切断でも継続 | 周期分岐ではセンサー／BLE状態を参照しない | 単体テスト済み。実機未確認 |
| 手動OFF・タイマー・点火失敗を優先 | `stopByUser()`、`tickPeriodic()`、温度制御の安全停止 | 単体テスト済み |
| センサー異常時の自動周期移行 | `sensorFaultPeriodic`、`migrateToPeriodic()` | 実装済み・引継ぎ／復旧継続テスト済み |
| 周期設定変更は次サイクルから反映 | active周期値をサイクル境界で更新 | 単体テスト済み |
| 再起動後に自動運転を再開しない | 運転状態をNVS保存せず、設定のみ復元 | 実装確認済み・実機再起動未確認 |

## 保存・通信互換性

- 既存NVSを保持し、新規キー `opmode`、`cyclemin`、`periodon`、`sensperiod` を追加した。
- 旧8フィールド `S,` コマンドを受け付け、温度制御の設定変更を維持する。
- 旧HTMLが参照するRフィールド20は互換値28のまま、末尾フィールド42に実バージョン29を追加した。新HTMLは末尾値を使って周期機能を有効化する。
- 周期状態はRフィールド35～41で通知する（運転方式、異常移行、周期、稼働、停止、次切替残り、移行設定）。

## OTA

- 子機ファームウェア、OTA認証、`min_spiffs.csv` の二重OTAパーティション、OTA中の子機運転禁止を変更していない。
- firmware.bin はOTAスロット上限1,966,080 bytes以内であることをビルド後に確認する。
- 実機への書き込みはオペレーターが行う。

## 未検証

- 子機不在・BLE切断状態での実機GPIO周期運転。
- 実機での冷却待機、本体側安全停止、点火失敗と周期移行の組み合わせ。
- NVS既存値を保持したOTA更新と再起動後の設定復元。
- 実機OTA転送、再接続、HTML v31/v32混在時の画面表示。
