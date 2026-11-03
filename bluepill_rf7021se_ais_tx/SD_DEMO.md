# SD単体デモの使い方

起動時にFAT16/FAT32カード直下の `demo.bin` を検証し、正常なら自動でループ再生します。
カードなし・初期化失敗・ファイルなし・不正ファイルの場合はUSB入力モードです。
カード交換は電源OFFで行います。通電中の再検出は行いません。

## 必要なファイルとビルド

`bluepill_rf7021se_ais_tx.ino` と **`AisDemoFormat.h` を同じスケッチフォルダ**に置きます。
ヘッダー不足による `No such file or directory` はIDEの古さではなく、ファイル配置が原因です。
Bill Greimanの **SdFat 2.2.3** とRoger Clark Arduino_STM32 / STM32F1コアを使用します。

実機確認済みの設定はSTM32F103C8 / STM32duino bootloader / 72MHz / Smallest(default)です。
現行スケッチは56,836バイト、グローバルRAM 9,080バイトです。
8KBブートローダを除いたC8のアプリ上限57,344バイトを超えないようにします。
`AIS_VERBOSE_DIAGNOSTICS=0` の軽量診断を維持してください。

## 接続

- SD：CS=PB12、SCK=PB13、MISO=PB14、MOSI=PB15、電源=3.3V。
- 自船NMEA：PB10（USART3 TX）から **38400bps・8N1**。PB11は未接続。
- プロッタへは3.3V UART信号をRS-422へ変換し、TX+/TX-をIN+/IN-へ接続。
  A/B表記の対応、変換器の電源・送信許可端子は製品仕様を確認します。
- デバッグ：PA9/PA10（USART1）、115200bps。送信LEDは **PB5**。
- RFモジュール・OLEDの既存配線はそのままです。

## デモの生成・操作

[AIS Traffic Scenario Toolkit](https://github.com/7m4mon/ais-traffic-scenario-toolkit) で実行します。

```powershell
python .\tools\ais_scenario_sd_export.py --timeline .\timeline\exhibition_gauntlet.jsonl --output .\sd_card\demo.bin --name "EXHIBITION DEMO"
```

生成ファイルをカード直下へコピーします。展示用サンプルは601秒周期、169,936バイトです。
新形式は自船RMC/GGA/HDTと他船AISを共通の時計でスケジュールします。
実際の伝送時間差は残るため、まずは等速で確認します。日時は各ループで同じ値を繰り返します。
自船のボーレートはファイル内に保存しないため、38400bpsへの変更時にカード再生成は不要です。

デモ中のUSB AIS入力は破棄します。デバッグUARTの `?`・`s`・`0` が利用でき、
`0` で停止してUSB入力へ戻せます。再開はリセットです。
読み取り・PLL・送信キューの異常ではデモを停止します。

2026-11-03、実機でSD再生モードとシリアル出力を確認しました。
容量対策・USB復旧の記録と配線表は[README](../README.md)を参照してください。
