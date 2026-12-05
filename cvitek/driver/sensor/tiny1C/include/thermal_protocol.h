/*
 * Giao thức truyền nhận khung hình Camera nhiệt Tiny1C giữa 3 miền:
 *   1. RTOS C906 (freertos / thermal_service.c)
 *   2. Linux C906 (thermal_bridge.c qua /dev/cvi-rtos-cmdqu + /dev/mem)
 *   3. Máy trạm / Trình xem (thermal_viewer.py qua TCP socket)
 *
 * Quy ước ABI:
 *   - Tất cả các trường trong thermal_header_t đều cố định 4 byte (Little-Endian),
 *     tổng kích thước Header luôn đúng bằng 64 byte (1 dòng D-Cache C906).
 *   - Không truyền con trỏ bộ nhớ qua TCP; chỉ truyền 64-byte Header nối tiếp
 *     bởi payload_bytes dữ liệu khung hình (98,304 byte hoặc 196,608 byte).
 *   - Cơ chế đồng bộ kéo (Single-Owner Pull Model): RTOS giữ cố định vùng nhớ
 *     phản hồi cho tới khi Linux đọc xong và gửi yêu cầu tiếp theo.
 */
#ifndef THERMAL_PROTOCOL_H
#define THERMAL_PROTOCOL_H
#include <stdint.h>

/* Định danh gói tin "THM1" (0x314D4854 ở định dạng Little-Endian) */
#define THERMAL_MAGIC 0x314d4854U /* bytes THM1 */
#define THERMAL_VERSION 1U

/* Kích thước Payload tối đa: Chế độ Kép (MODE_DUAL) = 256 * 192 * 4 = 196,608 byte */
#define THERMAL_MAX_PAYLOAD (256U * 192U * 4U)

/* Định danh IP Mailbox trên RTOS (khớp với IP_CAMERA = 7 trong rtos_cmdqu.h) */
#define THERMAL_IP 7U

/* Tập mã lệnh Mailbox điều khiển Camera nhiệt qua hàng đợi E_QUEUE_CAMERA */
#define THERMAL_START        0x40U /* Khởi tạo T3 (I2C5 + SPI0) và bật luồng Preview (MODE_IMAGE/TEMP/DUAL) */
#define THERMAL_CAPTURE      0x41U /* Thu 1 khung hình hoàn chỉnh từ cảm biến qua VoSPI SPI0 */
#define THERMAL_STOP         0x42U /* Dừng luồng Preview trên cảm biến */
#define THERMAL_FFC          0x43U /* Kích hoạt hiệu chuẩn màn trập FFC (OOC B-Update) */
#define THERMAL_INFO         0x44U /* Truy vấn trạng thái khởi tạo thiết bị Tiny1C */
#define THERMAL_SHUTTER_PROP 0x45U /* Đọc/Ghi tham số màn trập tự động & chống rơi (prop_auto_shutter_params) */
#define THERMAL_TPD_PROP     0x46U /* Đọc/Ghi tham số môi trường & Gain TPD (prop_tpd_params) */
#define THERMAL_CAL_CMD      0x47U /* Thực thi lệnh hiệu chuẩn / màn trập thủ công / RMCOVER / DPC / Flash */

/* Bit mã hóa tham số cho THERMAL_SHUTTER_PROP và THERMAL_TPD_PROP:
 *   - bit 31     : 0 = GET, 1 = SET (THERMAL_PARAM_WRITE_BIT)
 *   - bits 23..16: param_id (enum prop_auto_shutter_params / prop_tpd_params)
 *   - bits 15..0 : uint16_t value (khi SET)
 * Kết quả trả về (payload_bytes = 0): index_temp = param_id, index_image = value.
 */
#define THERMAL_PARAM_WRITE_BIT (1U << 31)

/* Mã lệnh phụ (bits 31..24 của param_ptr) cho THERMAL_CAL_CMD:
 *   - bits 31..24: sub_op
 *   - bits 23..16: arg1 (uint8_t)
 *   - bits 15..0 : arg0 (uint16_t)
 * Kết quả trả về (payload_bytes = 0): index_temp = sub_op, index_image = result_val.
 */
#define THERMAL_CAL_SHUTTER_MANUAL  0x01U /* arg0: 0=OPEN, 1=CLOSE */
#define THERMAL_CAL_SHUTTER_STA_GET 0x02U /* trả về (shutter_en << 8) | shutter_sta */
#define THERMAL_CAL_SHUTTER_STA_SET 0x03U /* arg0: 0=SHUTTER_CTL_DIS, 1=SHUTTER_CTL_EN */
#define THERMAL_CAL_RMCOVER_SWITCH  0x04U /* arg0: 0=RMCOVER_DIS, 1=RMCOVER_EN */
#define THERMAL_CAL_RMCOVER_CALC    0x05U /* arg0: zoom_scale (1/2/4) */
#define THERMAL_CAL_TPD_RECAL_1PT   0x06U /* arg0: temp_K (Kelvin nguyên) */
#define THERMAL_CAL_TPD_RECAL_2PT   0x07U /* arg1: 0=P1 thấp, 1=P2 cao; arg0: temp_K */
#define THERMAL_CAL_DPC_AUTO        0x08U /* arg0: wait_time_sec */
#define THERMAL_CAL_DPC_ADD         0x09U /* arg1: y (0..191), arg0: x (0..255) */
#define THERMAL_CAL_DPC_REMOVE      0x0AU /* arg1: y (0..191), arg0: x (0..255) */
#define THERMAL_CAL_CONFIG_SAVE     0x0BU /* arg0: prop_spi_cfg_module (0x00/0x05/0x0C) */
#define THERMAL_CAL_RESTORE_DEFAULT 0x0CU /* arg0: prop_default_cfg (0..5) */
#define THERMAL_CAL_CUR_VTEMP_GET   0x0DU /* trả về uint16_t vtemp */
#define THERMAL_CAL_TPD_POINT_GET   0x0EU /* arg1: y (0..191), arg0: x (0..255); trả về raw 1/16 K */

/* Các cờ xác nhận quyền sở hữu phần cứng gửi kèm trong param_ptr của lệnh THERMAL_START */
#define THERMAL_GPIO_OWNED (1U << 16) /* Xác nhận Linux đã nhường quyền điều khiển chân GPIOA15/GPIOA27 */
#define THERMAL_DMA_OWNED  (1U << 17) /* Xác nhận kênh DMA 0/1 dành riêng cho SPI0 trên RTOS */

/* Các cờ trạng thái chất lượng khung hình trong trường flags của thermal_header_t */
#define THERMAL_FLAG_SIMULATED           1U  /* Bit 0: Khung hình giả lập từ --simulate (không phải cảm biến thật) */
#define THERMAL_FLAG_SHUTTER_CLOSED      2U  /* Bit 1: Màn trập đang đóng (shutter_state == 0 trong VoSPI header) */
#define THERMAL_FLAG_FROZEN              4U  /* Bit 2: Điểm ảnh đang đóng băng (pix_freeze_state != 0) */
#define THERMAL_FLAG_HIGH_GAIN           8U  /* Bit 3: Cảm biến đang ở chế độ High Gain (gain_state == 1) */
#define THERMAL_FLAG_DUAL_INDEX_MISMATCH 16U /* Bit 4: Chỉ số khung ảnh (0xAA) và khung nhiệt (0xCC) lệch nhau */

/*
 * Cấu trúc Header cố định 64-byte dùng chung giữa RTOS C906, Linux và PC.
 * Payload đi kèm ngay sau Header:
 *   - MODE_IMAGE (0): 98,304 byte YUYV422 (256x192x2)
 *   - MODE_TEMP  (1): 98,304 byte Little-Endian Y16 nhiệt độ thô (256x192x2, Kelvin * 64)
 *   - MODE_DUAL  (2): 196,608 byte (98,304 byte đầu là YUYV422 + 98,304 byte sau là Y16)
 */
typedef struct {
    uint32_t magic, version, header_bytes;
    int32_t status;
    uint32_t seq, mode, width, height, payload_bytes, timestamp_ms;
    /* reserved[0]: signed BB_* status (two's complement);
     * reserved[1]: probe stage bits 31:24, NACK byte phase bits 23:16,
     *              I2C register bits 15:0. */
    uint32_t index_image, index_temp, flags, vtemp, reserved[2];
} thermal_header_t;

_Static_assert(sizeof(thermal_header_t) == 64, "thermal ABI");
#endif
