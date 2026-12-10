# Build, nạp và phát hành AllQuad

Tài liệu này là danh sách việc cần làm mỗi khi build, nạp hoặc phát hành.

Có hai bản phải luôn mới:

- **Bản online** (GitHub Pages: trang cấu hình + firmware mọi board cho mục nạp firmware): **CI tự làm**. Mỗi lần push lên `main` mà mọi job CI đều qua, job `pages` trong `.github/workflows/ci.yml` build lại trang + 11 board từ mã nguồn và đăng lên. Không cần commit `pages/`.
- **Bản offline trên máy** (`build/web/AllQuad-Configurator.html`, `firmware/`, `pages/`): **build xong là đồng bộ hết** bằng một lệnh:

```bat
tools\release.bat                 :: Windows (nháy đúp cũng được)
python tools/release.py           :: mọi hệ điều hành
```

---

## 1. Sửa gì thì phải làm gì

| Bạn vừa sửa | Việc cần làm |
|---|---|
| Mã firmware (`src/**`, trừ `src/web/ui/`) | `tools\release.bat` → kiểm thử (mục 6) → commit + push |
| Giao diện web (`src/web/ui/*`, `tools/i18n/*`) | `tools\release.bat` (trang nhúng trong firmware cũng đổi, nên build lại cả firmware) → commit + push |
| Chỉ muốn cập nhật trang GitHub, firmware giữ nguyên | `python tools/release.py --no-build` → commit + push |
| Thêm / đổi tham số | Như trên, thêm `node tools/gen_params_doc.js` (cần `build/tests`) để cập nhật `docs/PARAMS.md`; tham số mới chỉ thêm vào **cuối** `Config` và tăng phiên bản cấu hình |
| Chân / board (`src/hal/pinmap.*`, `board*.h`) | `python tools/check_pins.py` trước, rồi `tools\release.bat` |
| Phát hành phiên bản mới | Tăng `VERSION` trong `src/app/app.h` → `tools\release.bat` → kiểm thử → ghi thay đổi vào README → commit + push. CI tự tạo GitHub Release `vX.Y.Z` (firmware mọi board + trang offline + tay TX + SHA256SUMS) |

---

## 2. Phiên bản nằm ở đâu

| Thứ | Ở đâu | Ai tạo |
|---|---|---|
| Số phiên bản (vd. `2.2.0`) | `VERSION` trong `src/app/app.h`: **nơi duy nhất để sửa** | Bạn |
| Mã build web (vd. `52c1a29`) | Không lưu trong mã nguồn: 12 ký tự đầu SHA-256 của `build/web/AllQuad-Configurator.html` | `tools/make_pages.py`, tự đổi mỗi khi giao diện đổi |
| Bản đã đăng | `pages/version.json` + `<meta name="aq-version">` / `<meta name="aq-build">` trong `pages/index.html` | `tools/make_pages.py` |
| Dòng "Ứng dụng web v… · bản …" | `pwaInfo()` trong `src/web/ui/tools.js`, hiện ở `#pwaInfo` (màn hình kết nối) | Đọc hai thẻ meta trên |

Trang đang mở hiện mã build khác `pages/version.json` trên máy nghĩa là bạn đang xem một bản khác: bản trên GitHub chưa được push lại, hoặc bản cũ trong cache trình duyệt. Xem mục 8.

---

## 3. `tools/release.py` làm gì

1. `tools/embed_web.py`: gộp giao diện thành `build/web/AllQuad-Configurator.html`, `index.html`, `src/web/web_ui_data.h`, `web_ui_lite.h`.
2. `pio run -e <env>`: build firmware từng board (mặc định cả 11 board phát hành).
3. Chép ảnh firmware vào `firmware/` theo tên phát hành (`tools/aqflash.py` lấy file ở đây).
4. `tools/make_pages.py`: tạo lại `pages/` gồm trang, `version.json`, `firmware/*.bin`, `firmware/manifest.json` (kích thước + SHA-256), các file PWA.
5. Kiểm tra: mã build trong `version.json` = trong `pages/index.html` = của `build/web`; số phiên bản khớp `app.h`; báo board nào chưa build hoặc còn file cũ.
6. `docs/PARAMS.md` (khi có Node và `build/tests`).

Gặp lỗi ở bước nào thì dừng ngay ở bước đó, nên không có bản nửa cũ nửa mới nào được đăng.

| Tuỳ chọn | Dùng khi |
|---|---|
| (không có) | Bình thường: build và đồng bộ tất cả |
| `-e esp32s3_n16r8` (lặp được) | Thử nhanh một board. Các board khác giữ file cũ, script sẽ cảnh báo. **Đừng push `pages/` sau lần chạy này** mà không chạy lại đầy đủ |
| `--no-build` | Chỉ đồng bộ web + `pages/` từ `.pio/build` sẵn có |
| `--no-docs` | Bỏ bước `docs/PARAMS.md` |

Các board phát hành (env PlatformIO): `esp32s3_n16r8`, `esp32dev`, `esp32s3`, `esp32c6`, `esp32p4`, `bridge_esp32c3`, `stm32h743_devebox`, `stm32h743_weact`, `stm32f405`, `stm32f722`, `blackpill_f411ce`. Danh sách gốc là `BOARDS` trong `tools/make_pages.py`. Thêm board mới thì thêm vào đó (và `platformio.ini`, `.github/workflows/ci.yml`).

---

## 4. Các thư mục đầu ra

| Thư mục / file | Chứa | Commit? |
|---|---|---|
| `.pio/build/<env>/` | Kết quả PlatformIO (`firmware.bin`, `firmware.factory.bin`, `firmware.signed.bin`) | Không (`.gitignore`) |
| `build/web/` | Trang cấu hình cho laptop (`AllQuad-Configurator.html`), bản dev, bản lite | Không |
| `src/web/web_ui_data.h`, `web_ui_lite.h` | Trang nén gzip nhúng trong firmware ESP32 | **Có** |
| `firmware/` | Ảnh firmware theo tên phát hành | Có |
| `pages/` | Bản sao trang GitHub Pages trên máy: trang + firmware + `version.json` (dùng offline, hoặc đăng tay bằng `pages.yml`) | Có (không bắt buộc: bản online do CI tự build) |

---

## 5. Nạp firmware

**Trước khi nạp:** sao lưu cấu hình (trang cấu hình → Hệ thống → *Tải file sao lưu*, hoặc `diff` trong CLI). File gộp (`*-full.bin`) đưa cấu hình về mặc định.

| Cách | Lệnh / thao tác | Ghi chú |
|---|---|---|
| PlatformIO | `pio run -e <env> -t upload` | STM32 lần đầu: giữ BOOT0, bấm RESET để vào DFU |
| Trang cấu hình | *Nạp firmware qua USB* | ESP32 qua ROM bootloader, STM32 qua DFU/WebUSB (Windows cần WinUSB qua Zadig một lần). Trang tự tải file sao lưu trước khi nạp. Bản GitHub Pages có sẵn mục *Bản phát hành trên trang này* |
| ESP32-S3 N16R8 (Windows) | `tools\aqflash.bat` | Nạp `firmware/AllQuad-esp32s3-n16r8-full.bin` rồi tự chạy `aqtest`. **Chạy `release` trước** để `firmware/` là bản mới |
| WiFi (OTA, ESP32) | Trang cấu hình → Hệ thống → *Cập nhật qua WiFi* | Chọn `firmware.bin`, hoặc `firmware.signed.bin` nếu đã bật ký số. Không chạy bình thường trong 15 s đầu thì tự quay về bản cũ |

**Ký số OTA (tuỳ chọn):** `python tools/ota_sign.py keygen` một lần. Khoá riêng nằm ở `~/.allquad/ota_private.pem`: **sao lưu nó**, mất khoá thì chỉ còn cách nạp qua USB. Khi đã có khoá, mỗi lần build ESP32 sẽ tự tạo thêm `firmware.signed.bin`.

**Sau khi nạp:**
1. `tools\aqtest.bat`: gửi `status` / `perf` / `tasks` qua USB, ghi kết quả ra `tools\aqtest_log.txt`.
2. Mở trang cấu hình, kiểm tra phiên bản ở Hệ thống → *Đang chạy*.
3. Nếu cần, khôi phục cấu hình từ file sao lưu.
4. Thử trên bàn: `python tools\hitl.py COM5 --auto` (motor đứng yên, xem `docs/HITL.md`). Thử motor thì tháo cánh.

---

## 6. Kiểm thử trước khi push

| Lệnh | Kiểm tra gì |
|---|---|
| `sh tools/run_tests.sh` (Linux / WSL / Git Bash) | Đầy đủ: chân, unit test, MAVLink, mô phỏng, fuzz, HITL giả lập, WebAssembly, giao diện (Playwright) |
| `python tools/check_pins.py` | Trùng / sai chân giữa các board |
| `pio run -e stm32f405_qemu && sh tools/qemu_f405.sh` | Firmware F405 khởi động trong QEMU |
| CI (`.github/workflows/ci.yml`) | Tự chạy mỗi lần push: unit test, mô phỏng, build mọi board |

---

## 7. Phát hành lên GitHub

1. `tools\release.bat` (đầy đủ, không `-e`), không có `FAIL` hay `WARNING`: bản offline trên máy mới.
2. Kiểm thử (mục 6).
3. `git add -A`, `git commit`, `git push` lên `main`. Phải gồm `src/web/web_ui_data.h` (trang nhúng trong firmware ESP32).
4. CI chạy toàn bộ kiểm thử (~25 phút); qua hết thì job `pages` build lại trang + firmware từ mã nguồn và đăng lên GitHub Pages (CDN giữ bản cũ thêm khoảng 10 phút). Có lỗi thì trang online giữ bản cũ.
5. Mở `https://minh2kk.github.io/AllQuad/version.json`: trường `version` là bản vừa push. Trường `build` có thể khác `pages/version.json` trên máy nếu máy build bằng công cụ khác (minify), không sao.
6. Cần đăng tay đúng thư mục `pages/` trên máy: GitHub → Actions → `pages` → *Run workflow*.
6. App đã cài tự cập nhật: không nối FC thì cập nhật ngay, đang nối thì hiện thanh "Có bản mới".

---

## 8. Lỗi hay gặp

| Hiện tượng | Nguyên nhân / cách sửa |
|---|---|
| Trang online chưa lên bản mới | CI chưa chạy xong hoặc có job lỗi (xem tab Actions), hoặc trình duyệt dùng bản cache: chờ vài phút rồi mở lại trang |
| App không tự cập nhật | Phải có mạng; mã build trên GitHub phải khác bản đang mở. Kiểm tra `version.json` trên mạng (CI đã đăng chưa) |
| `pages/` có firmware cũ mang số phiên bản mới | Lần chạy trước dùng `-e` hoặc `--no-build`. Chạy lại `tools\release.bat` đầy đủ |
| `aqflash` nạp bản cũ | `firmware/` chưa được cập nhật. Chạy `release` trước |
| `make_pages.py` báo thiếu `AllQuad-Configurator.html` | Chạy `tools/embed_web.py` (`release` tự làm) |
| Không tìm thấy `pio` | Cài PlatformIO, hoặc dùng `release.bat` (tự tìm `~\.platformio\penv`) |
| `No module named 'esptool'` (build ESP32 hỏng ở bước tạo `firmware.bin`) | Python riêng của PlatformIO thiếu esptool: `& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -m pip install esptool`, rồi chạy lại. `release.py` kiểm tra việc này trước khi build |
| ESP32 DevKit 4 MB báo lỗi khi cập nhật WiFi | Bảng phân vùng cũ: nạp file gộp `AllQuad-esp32dev-full.bin` qua USB một lần (sao lưu trước) |

---

## 9. Sao lưu: cái gì nằm ở đâu

| Thứ cần giữ | Bản chính | Bản dự phòng |
|---|---|---|
| Mã nguồn | GitHub `minh2kk/AllQuad` (`main`) | Bản clone trên máy (`git pull` thường xuyên) |
| Firmware từng phiên bản | GitHub Releases `vX.Y.Z` (tạo khi tăng `VERSION`) | Artifacts của từng lần chạy CI (90 ngày), `firmware/` trên máy |
| Trang cấu hình | GitHub Pages (bản mới nhất) | `build/web/AllQuad-Configurator.html`, file HTML trong mỗi Release |
| Cấu hình của drone | Flash của FC (H743 / F405: hai bản A/B) | Bản tự động trong trình duyệt (30 bản / FC), file sao lưu `.txt` bạn tải về |
| Khoá ký OTA (nếu dùng) | `~/.allquad/ota_private.pem` | **Chỉ có bạn giữ**: chép ra USB / két riêng, không đưa lên GitHub |

Nạp firmware cũ hơn không làm mất cấu hình của firmware mới (README, mục *Sao lưu*). Trước khi nạp, trang tự giữ một bản sao lưu trong trình duyệt và (nếu tick) tải file `.txt`.

