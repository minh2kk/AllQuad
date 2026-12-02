# Ghi chú cho Claude khi làm việc trên AllQuad

- Trả lời chủ dự án bằng tiếng Việt.
- Bản làm việc chính: `C:\Users\minhv\Documents\CODE\Project\AllQuad` (Windows). Các file trong project claude.ai chỉ là bản sao tham khảo, có thể cũ.

## Quy tắc: build xong là đồng bộ hết

Mỗi lần build lại firmware hoặc sửa giao diện web (`src/web/ui/`, `tools/i18n/`), không dừng ở `pio run`. Phải chạy:

```
python tools/release.py        # hoặc tools\release.bat
```

Lệnh này làm theo thứ tự: embed_web → build mọi board → `firmware/` → `pages/` (version.json, manifest) → kiểm tra mã build khớp: bản offline trên máy. Bản online (GitHub Pages) do job `pages` của CI tự build và đăng sau mỗi lần push lên `main` qua hết CI. Chi tiết và danh sách việc khác: `docs/BUILD.md`.

Phiên làm việc trên đám mây (không chạy được PlatformIO trên máy chủ dự án): build / test trong container, push, theo dõi CI; nếu máy đang nối thì ghi `build/web/AllQuad-Configurator.html` mới vào máy (git không quản lý `build/`).

- Chỉ build một board (`-e`) để thử: được, nhưng trước khi báo xong hoặc trước khi commit `pages/` phải chạy lại bản đầy đủ. Không để `pages/` mang firmware cũ dưới số phiên bản mới.
- Kết quả phải không có `FAIL` / `WARNING`. Nếu có, sửa rồi mới báo xong.
- Số phiên bản chỉ sửa ở `VERSION` trong `src/app/app.h`. Mã build web tự sinh, không sửa tay.
- Đổi tham số thì cập nhật `docs/PARAMS.md` (`node tools/gen_params_doc.js`). Đổi cách build / nạp thì cập nhật `docs/BUILD.md`.
- Khi báo xong, ghi rõ: phiên bản, mã build web (7 ký tự), board nào đã build, và việc còn lại (commit + push).
- Chủ dự án đã yêu cầu (02/12/2026): **mỗi lần làm mới firmware thì tự commit + push lên GitHub luôn** (fetch / rebase trước, theo dõi CI tới khi xanh, kể cả job `pages`). Ghi commit theo nội dung thay đổi.
