# ws1_nav2_code

まっちゃのファームウェア。

## フォルダ
| フォルダ | 中身 |
|---|---|
| `firmware_446re_main` | STM32F446RE用（PlatformIO、Arduinoフレームワーク） |

マイコンごとに `firmware_〜` フォルダを分ける。中の `src`・`include`・`lib`・`test` はPlatformIOの決まった構成なので、名前を変えない。

## firmware_446re_main
今は、Nucleo-F446REでモーター1個の速度制御（PI＋フィードフォワード）を試す段階。

1. VS Codeで `firmware_446re_main` フォルダを開き、ビルドして書き込む
2. Nucleoの青いボタンを押すと、100 → 200 → 0 → -100 → 0 rpm を3秒ずつ回す
3. 目標・速度・デューティがシリアル（115200 bps）にCSVで出る
