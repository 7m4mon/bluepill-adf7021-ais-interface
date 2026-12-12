# AIS Plotter Test Interface

A small bench-test interface for feeding simulated AIS targets into an AIS receiver or chart plotter.

<img width="1926" height="2205" alt="Image" src="https://github.com/user-attachments/assets/ad5c90ec-f1c4-4f88-93ef-8c4624801fd4" />

## Why I Built It

I originally looked at using a commercial AIS test unit such as the Quark-elec AT011.

However, its USB virtual COM port is intended for the vendor's configuration software, and it does not provide a public command/API for injecting arbitrary vessel data from an external scenario generator.

Because the goal was to control simulated AIS targets from a PC in real time, I decided to build the RF interface myself.

## Purpose

The goal of this project is **not to build a general-purpose AIS transmitter**.

It is intended as the RF output stage of an AIS plotter test environment, where target position, speed, course, CPA/TCPA scenarios, and collision-warning cases are generated on a PC and then presented to real AIS equipment.

## Hardware

- STM32F103C8T6 "Bluepill" (64 KB Flash verified on the prototype)
- RF7021SE module
- Analog Devices ADF7021
- 19.68 MHz reference
- External VCO in the AIS band
- 128x32 SSD1306 OLED
- USB serial input
- Separate debug UART
- 3.3V SPI microSD module (FAT16/FAT32, SPI2)
- UART-to-RS-422 driver for synchronized own-ship GPS output

## Data Flow

```text
PC / Scenario Generator
        |
        | USB serial
        v
STM32F103
        |
        | AIS framing
        | FCS / bit stuffing / NRZI
        v
ADF7021 / RF7021SE
        |
        v
Closed RF test setup
        |
        v
AIS receiver / chart plotter
```

## Notes

The prototype was verified with an RTL-SDR and AIS-catcher in a closed test setup.

The ADF7021 Gaussian filter uses BT=0.5, while AIS specifies BT=0.4, so this project should be treated as a **bench-test signal source**, not a standards-compliant AIS transmitter.

In the current bench setup, the firmware processes one single-fragment AIS sentence in approximately **10 sentences per second**.

## 2026-12-12: 実機動作確認

SDカードからの単体デモと、自船NMEA出力を組み合わせた構成について、ユーザー環境で動作確認できました。
他船AISはRF7021SEへ、自船RMC/GGA/HDTはPB10（USART3 TX）からMAX485を介して
プロッタの差動NMEA入力へ接続し、共通の再生時計で出力します。
自船NMEAは **38400bps・8N1**、デバッグUARTはPA9/PA10の115200bpsです。

使用するのは下記のC8軽量版です。SDファイルの作成・配線・運用方法は、
[SD単体デモの手順](bluepill_rf7021se_ais_tx/SD_DEMO.md)を参照してください。

## 2026-11-03: SD単体デモと自船GPS同期

PCを接続せずに、SDカード上のシナリオを繰り返し再生するモードを追加しました。
実機でSD再生モードへの移行とシリアル出力を確認し、自船NMEAを38400bpsに設定しました。

起動時にFAT16/FAT32のSDカードと、ルートの `demo.bin` を確認します。
全レコード・本文CRC32を検証してから再生し、自船文はNMEAチェックサムも検証します。
カード・ファイルが使用できない場合は従来のUSB入力モードへ移行します。
カードの再検出は次の起動時だけです。読み取り専用で使用し、カード交換は電源OFFで行います。

```text
SD demo.bin ── 共通の再生時計
                 ├ 他船AIS ── RF7021SE ── 閉じた試験系の受信機
                 └ 自船RMC/GGA/HDT ── USART3 ── RS-422変換器 ── プロッタ
```

同時刻のデータは自船出力開始を優先します。シリアル伝送・RF処理の時間差は残ります。
OLEDにシナリオ名・経過時間・ループ番号・AIS送信数を表示します。
デモ中のUSB AIS入力は破棄し、デバッグUARTの `0` で停止してUSB入力へ戻せます。
再生中の読取異常・PLL異常・自船送信キューあふれではデモを停止します。

### 配線とシリアル設定

| 用途 | Bluepill | 設定・接続先 |
|---|---|---|
| SD CS | PB12 | CS |
| SD SCK / MISO / MOSI | PB13 / PB14 / PB15 | SPI2 |
| SD電源 | 3.3V / GND | 5Vを接続しない |
| 自船NMEA TX | PB10（USART3） | **38400bps・8N1**、RS-422ドライバへ |
| 自船UART RX | PB11 | 未接続 |
| デバッグ TX / RX | PA9 / PA10（USART1） | **115200bps** |
| 送信LED | **PB5** | 旧PB13／PB10から移動。抵抗・極性は維持 |
| PCからのAIS入力 | USB CDC | USB端子 |

RFモジュールとOLEDの既存配線は変更しません。
PB10は3.3Vロジック出力なので、プロッタのIN+/IN-にはRS-422変換回路を介して接続します。
MAX3485などの3.3V品のほか、MAX485もVCCを5Vにして送信入力を3.3Vで駆動できます。
MAX485のDI・DE・/REはHIGH入力しきい値2.0Vです。送信専用ではROを未接続にし、
モジュール固有の5Vプルアップ等も確認してください。
[MAX485公式データシート](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX1487-MAX491.pdf)

### シナリオの作成

[AIS Traffic Scenario Toolkit](https://github.com/7m4mon/ais-traffic-scenario-toolkit) で生成します。

```powershell
python .\tools\ais_scenario_sd_export.py --timeline .\timeline\exhibition_gauntlet.jsonl --output .\sd_card\demo.bin --name "EXHIBITION DEMO"
```

生成ファイルをSDのルートへ `demo.bin` としてコピーします。
自船RMC/GGA/HDTを含む `AISDEMO2` と、旧AIS専用の `AISDEMO1` に対応しています。
日時はファイル内の値を繰り返し、RTCで現在日時へ更新する処理は行いません。
形式・制限は[ツールキット側の説明](https://github.com/7m4mon/ais-traffic-scenario-toolkit/blob/main/docs/sd_demo.md)を参照してください。

### C8の容量対策とUSB復旧

実チップをST-Linkで確認した結果、Flashは64KBでした。
8KBのSTM32duinoブートローダを使う場合、アプリの上限は **57,344バイト** です。
旧コアの「Maximum 65536」という表示はブートローダ分を引かないため、100%未満でも超過し得ます。

以前の60,260バイト版は容量を超えており、アプリ領域には先頭57,344バイトだけが入っていました。
さらに既存ブートローダの一部破損と、起動直後のHardFaultを確認しました。
全Flashのバックアップ後、C8軽量版と正常なPC13ブートローダを書込み・読み戻し照合し、USBシリアルが復旧しました。
この環境では復旧後COM14になりましたが、COM番号はPC環境により異なります。

- IDE設定：Generic STM32F103C / **STM32F103C8** / STM32duino bootloader / 72MHz / Smallest(default)
- 現行スケッチ：**56,836バイト**（実アプリ領域の残り508バイト）
- グローバルRAM：**9,080バイト**（スタック等に残り11,400バイト）
- 周波数設定の整数演算化と `AIS_VERBOSE_DIAGNOSTICS=0` による診断表示短縮で軽量化
- 旧浮動小数点実装との周波数計算比較840,021ケース、ツールキット側78テストを確認

ST-Linkで書く場合も、STM32duinoブートローダ用にビルドしたアプリの配置先は **0x08002000** です。
通常のArduino USB書込みに戻す際は、実チップに合わせたC8設定と復旧後のCOMポートを使用します。

## Publication Policy

This repository documents the hardware architecture, signal-processing flow, and plotter-test concept.

It does **not** provide a ready-to-use firmware image or a turn-key procedure for transmitting arbitrary vessel identities and positions over public AIS channels.

The reusable part of the project is the **AIS target / scenario generation and plotter evaluation workflow**.

## Safety

AIS frequencies are used for maritime safety.

Any RF testing must be performed only in a closed test environment using suitable shielding, attenuation, dummy loads, or direct coupling, and in accordance with local regulations.

## Article

[bluepill-adf7021-ais-interface](https://nomulabo.com/bluepill-adf7021-ais-interface/)
