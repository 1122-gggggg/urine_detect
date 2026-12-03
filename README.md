# AMB82-Mini 尿液試紙讀取器

用 AMB82-Mini 的相機讀取十項尿液試紙。韌體會自動對齊取樣區、合併多幀影像的色彩讀值，並使用 CIEDE2000 色差比對參考色。可依各試紙色塊的反應時間讀取，結果可從序列埠或區域網路的繁體中文網頁查看。

## 快速開始

1. 在 Arduino IDE 安裝 AmebaPro2 開發板套件，選擇 **AMB82-Mini**，並安裝 Larry Bank 的 **JPEGDEC** 函式庫。
2. 將專案資料夾命名為 `amb82_urine_reader`，並將 `wifi_credentials.h.example` 複製為 `wifi_credentials.h`。填入 Wi‑Fi 資料可啟用網頁，SSID 留空時使用序列埠。
3. 開啟 `amb82_urine_reader.ino` 並上傳。序列監控視窗設為 `115200`，輸入 `d` 開始計時讀取，或使用裝置印出的網址開啟網頁。

`tools/` 提供影像擷取、色彩校正與試紙讀取工具。更換試紙品牌或照明時，請依實際條件重新建立參考色表。

本專案為原型，僅供開發測試。
