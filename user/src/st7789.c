#include "st7789.h"
#include "spi.h"
#include <stdio.h>
#include <string.h>

/*
 * st7789.c
 * ------------------------------------------------------------
 * ST7789 驱动实现：负责控制屏幕初始化、窗口设置、
 * SPI 数据传输和缓存式渲染。
 *
 * 由于该屏幕的显示内容往往包括图标、菜单和数值标签，
 * 体验要求高速刷新并降低 CPU 占用。故实现中使用了命令队列、
 * 帧缓冲和 DMA 传输方式，把复杂绘制操作拆分为可批处理的步骤。
 */

extern SPI_HandleTypeDef hspi1;  // 中文说明：SPI外设句柄

static const uint8_t g_font5x7[] = {
  0x00, 0x00, 0x00, 0x00, 0x00, // (space)
  0x00, 0x00, 0x5F, 0x00, 0x00, // !
  0x00, 0x07, 0x00, 0x07, 0x00, // "
  0x14, 0x7F, 0x14, 0x7F, 0x14, // #
  0x24, 0x2A, 0x7F, 0x2A, 0x12, // $
  0x23, 0x13, 0x08, 0x64, 0x62, // %
  0x36, 0x49, 0x56, 0x20, 0x50, // &
  0x00, 0x08, 0x07, 0x03, 0x00, // '
  0x00, 0x1C, 0x22, 0x41, 0x00, // (
  0x00, 0x41, 0x22, 0x1C, 0x00, // )
  0x08, 0x2A, 0x1C, 0x2A, 0x08, // *
  0x08, 0x08, 0x3E, 0x08, 0x08, // +
  0x00, 0x80, 0x70, 0x30, 0x00, // ,
  0x08, 0x08, 0x08, 0x08, 0x08, // -
  0x00, 0x00, 0x60, 0x60, 0x00, // .
  0x20, 0x10, 0x08, 0x04, 0x02, // slash
  0x3E, 0x51, 0x49, 0x45, 0x3E, // 0
  0x00, 0x42, 0x7F, 0x40, 0x00, // 1
  0x42, 0x61, 0x51, 0x49, 0x46, // 2
  0x21, 0x41, 0x45, 0x4B, 0x31, // 3
  0x18, 0x14, 0x12, 0x7F, 0x10, // 4
  0x27, 0x45, 0x45, 0x45, 0x39, // 5
  0x3C, 0x4A, 0x49, 0x49, 0x30, // 6
  0x01, 0x71, 0x09, 0x05, 0x03, // 7
  0x36, 0x49, 0x49, 0x49, 0x36, // 8
  0x06, 0x49, 0x49, 0x29, 0x1E, // 9
  0x00, 0x36, 0x36, 0x00, 0x00, // :
  0x00, 0x56, 0x36, 0x00, 0x00, // ;
  0x00, 0x08, 0x14, 0x22, 0x41, // <
  0x14, 0x14, 0x14, 0x14, 0x14, // =
  0x41, 0x22, 0x14, 0x08, 0x00, // >
  0x02, 0x01, 0x51, 0x09, 0x06, // ?
  0x32, 0x49, 0x79, 0x41, 0x3E, // @
  0x7E, 0x11, 0x11, 0x11, 0x7E, // A
  0x7F, 0x49, 0x49, 0x49, 0x36, // B
  0x3E, 0x41, 0x41, 0x41, 0x22, // C
  0x7F, 0x41, 0x41, 0x22, 0x1C, // D
  0x7F, 0x49, 0x49, 0x49, 0x41, // E
  0x7F, 0x09, 0x09, 0x09, 0x01, // F
  0x3E, 0x41, 0x49, 0x49, 0x7A, // G
  0x7F, 0x08, 0x08, 0x08, 0x7F, // H
  0x00, 0x41, 0x7F, 0x41, 0x00, // I
  0x20, 0x40, 0x41, 0x3F, 0x01, // J
  0x7F, 0x08, 0x14, 0x22, 0x41, // K
  0x7F, 0x40, 0x40, 0x40, 0x40, // L
  0x7F, 0x02, 0x0C, 0x02, 0x7F, // M
  0x7F, 0x04, 0x08, 0x10, 0x7F, // N
  0x3E, 0x41, 0x41, 0x41, 0x3E, // O
  0x7F, 0x09, 0x09, 0x09, 0x06, // P
  0x3E, 0x41, 0x51, 0x21, 0x5E, // Q
  0x7F, 0x09, 0x19, 0x29, 0x46, // R
  0x46, 0x49, 0x49, 0x49, 0x31, // S
  0x01, 0x01, 0x7F, 0x01, 0x01, // T
  0x3F, 0x40, 0x40, 0x40, 0x3F, // U
  0x1F, 0x20, 0x40, 0x20, 0x1F, // V
  0x3F, 0x40, 0x38, 0x40, 0x3F, // W
  0x63, 0x14, 0x08, 0x14, 0x63, // X
  0x07, 0x08, 0x70, 0x08, 0x07, // Y
  0x61, 0x51, 0x49, 0x45, 0x43, // Z
  0x00, 0x00, 0x7F, 0x41, 0x41, // [
  0x02, 0x04, 0x08, 0x10, 0x20, // backslash
  0x41, 0x41, 0x7F, 0x00, 0x00, // ]
  0x04, 0x02, 0x01, 0x02, 0x04, // ^
  0x40, 0x40, 0x40, 0x40, 0x40, // _
  0x00, 0x01, 0x02, 0x04, 0x00, // `
  0x20, 0x54, 0x54, 0x54, 0x78, // a
  0x7F, 0x48, 0x44, 0x44, 0x38, // b
  0x38, 0x44, 0x44, 0x44, 0x20, // c
  0x38, 0x44, 0x44, 0x48, 0x7F, // d
  0x38, 0x54, 0x54, 0x54, 0x18, // e
  0x08, 0x7E, 0x09, 0x01, 0x02, // f
  0x08, 0x14, 0x54, 0x54, 0x3C, // g
  0x7F, 0x08, 0x04, 0x04, 0x78, // h
  0x00, 0x44, 0x7D, 0x40, 0x00, // i
  0x20, 0x40, 0x44, 0x3D, 0x00, // j
  0x00, 0x7F, 0x10, 0x28, 0x44, // k
  0x00, 0x41, 0x7F, 0x40, 0x00, // l
  0x7C, 0x04, 0x18, 0x04, 0x78, // m
  0x7C, 0x08, 0x04, 0x04, 0x78, // n
  0x38, 0x44, 0x44, 0x44, 0x38, // o
  0x7C, 0x14, 0x14, 0x14, 0x08, // p
  0x08, 0x14, 0x14, 0x18, 0x7C, // q
  0x7C, 0x08, 0x04, 0x04, 0x08, // r
  0x48, 0x54, 0x54, 0x54, 0x20, // s
  0x04, 0x3F, 0x44, 0x40, 0x20, // t
  0x3C, 0x40, 0x40, 0x20, 0x7C, // u
  0x1C, 0x20, 0x40, 0x20, 0x1C, // v
  0x3C, 0x40, 0x30, 0x40, 0x3C, // w
  0x44, 0x48, 0x30, 0x48, 0x44, // x
  0x0C, 0x50, 0x50, 0x50, 0x3C, // y
  0x44, 0x64, 0x54, 0x4C, 0x44, // z
  0x00, 0x08, 0x36, 0x41, 0x00, // {
  0x00, 0x00, 0x7F, 0x00, 0x00, // |
  0x00, 0x41, 0x36, 0x08, 0x00, // }
  0x02, 0x01, 0x02, 0x04, 0x02, // ~
};

#define ST7789_FONT_WIDTH 5 // 中文说明：ASCII字体基础宽度（像素）
#define ST7789_FONT_HEIGHT 7 // 中文说明：ASCII字体基础高度（像素）
#define ST7789_ASCII_SCALE 2 // 中文说明：ASCII字体放大倍数
#define ST7789_ASCII_ADVANCE (ST7789_FONT_WIDTH * ST7789_ASCII_SCALE + 2) // 中文说明：ASCII字符横向步进（像素）
#define ST7789_CJK_WIDTH 16 // 中文说明：中文字体宽度（像素）
#define ST7789_CJK_HEIGHT 16 // 中文说明：中文字体高度（像素）
#define ST7789_RAMWR 0x2C // 中文说明：ST7789写入显存命令
#define ST7789_CASET 0x2A // 中文说明：ST7789列地址设置命令
#define ST7789_RASET 0x2B // 中文说明：ST7789行地址设置命令

#define ST7789_COLOR_BLACK 0x0000 // 中文说明：黑色RGB565颜色值
#define ST7789_COLOR_WHITE 0xFFFF // 中文说明：白色RGB565颜色值
#define ST7789_COLOR_YELLOW 0xFFE0 // 中文说明：黄色RGB565颜色值
#define ST7789_COLOR_BLUE 0x001F // 中文说明：蓝色RGB565颜色值
#define ST7789_COLOR_GREEN 0x07E0 // 中文说明：绿色RGB565颜色值
#define ST7789_COLOR_RED 0xF800 // 中文说明：红色RGB565颜色值
#define ST7789_FRAME_COMMAND_CAPACITY 112U // 中文说明：帧缓冲区命令最大容量
#define ST7789_FRAME_TEXT_CAPACITY 48U // 中文说明：帧缓冲区文本最大字符数
#define ST7789_FRAME_TRANSFER_ROWS 2U // 中文说明：每次DMA传输的显示行数
#define ST7789_FRAME_TASK_ROWS 8U // 中文说明：每个显示任务的行数

#define ST7789_CHAR_INDEX(c) ((uint8_t)(c) - 32) // 中文说明：将ASCII字符转换为字模表索引

typedef enum
{
  ST7789_FRAME_COMMAND_RECT = 0,
  ST7789_FRAME_COMMAND_TEXT = 1,
  ST7789_FRAME_COMMAND_BITMAP48 = 2
} ST7789_FrameCommandType_t;  // 中文说明：LCD帧绘制命令类型枚举

typedef struct
{
  uint8_t type;  // 中文说明：用于记录或传递type相关数据的变量
  uint16_t x;  // 中文说明：用于记录或传递x相关数据的变量
  uint16_t y;  // 中文说明：用于记录或传递y相关数据的变量
  union
  {
    struct
    {
      uint16_t w;  // 中文说明：用于记录或传递w相关数据的变量
      uint16_t h;  // 中文说明：用于记录或传递h相关数据的变量
      uint16_t color;  // 中文说明：用于记录或传递color相关数据的变量
    } rect;  // 中文说明：用于记录或传递rect相关数据的变量
    struct
    {
      uint16_t fg_color;  // 中文说明：用于记录或传递fg color相关数据的变量
      uint16_t bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
      uint8_t scale;  // 中文说明：用于记录或传递scale相关数据的变量
      char text[ST7789_FRAME_TEXT_CAPACITY];  // 中文说明：用于记录或传递text相关数据的变量
    } text;  // 中文说明：用于记录或传递text相关数据的变量
    struct
    {
      uint16_t fg_color;  // 中文说明：用于记录或传递fg color相关数据的变量
      uint16_t bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
      const uint64_t *rows;  // 中文说明：用于记录或传递rows相关数据的变量
    } bitmap48;  // 中文说明：用于记录或传递bitmap48相关数据的变量
  } data;  // 中文说明：待发送、接收或解析的数据缓冲区
} ST7789_FrameCommand_t;  // 中文说明：LCD帧绘制命令结构

static ST7789_FrameCommand_t g_frame_commands[ST7789_FRAME_COMMAND_CAPACITY];  // 中文说明：LCD帧绘制命令数组
static uint16_t g_frame_command_count = 0U;  // 中文说明：当前帧绘制命令数量
static uint16_t g_frame_background_color = 0U;  // 中文说明：LCD帧背景色
static uint8_t g_frame_active = 0U;  // 中文说明：LCD帧绘制是否正在进行
static uint8_t g_frame_rendering = 0U;  // 中文说明：LCD帧内容是否正在渲染
static uint8_t g_frame_dma_pending = 0U;  // 中文说明：LCD帧DMA传输是否正在等待
static uint8_t g_frame_setup_step = 0U;  // 中文说明：LCD帧初始化阶段
static uint16_t g_frame_next_y = 0U;  // 中文说明：当前帧下一渲染行坐标
static uint8_t g_frame_column_command = ST7789_CASET;  // 中文说明：LCD帧列传输命令缓存
static uint8_t g_frame_row_command = ST7789_RASET;  // 中文说明：LCD帧逐行绘制命令缓存
static uint8_t g_frame_memory_command = ST7789_RAMWR;  // 中文说明：LCD帧显存写入命令缓存
static uint8_t g_frame_window_data[4U];  // 中文说明：LCD帧窗口参数缓冲区
/* 双行 RGB565 发送缓冲区，避免为整屏像素额外占用 RAM。 */
static uint8_t g_frame_transfer_buffer[ST7789_WIDTH * 2U * ST7789_FRAME_TRANSFER_ROWS];  // 中文说明：LCD帧DMA发送缓冲区

/*
 * ST7789_AppendRectCommand
 * ------------------------------------------------------------
 * 把矩形填充请求追加进入当前帧命令队列。
 *
 * 这里不直接执行屏幕写入，而是把绘制任务先缓存到 g_frame_commands[]
 * 中，待整个帧完成后再统一刷新到 LCD。
 *
 * 这样做的好处是：
 *   - 可合并多个绘制命令，减少 SPI 事务开销；
 *   - 可在一帧里一次性完成多块区域绘制；
 *   - 能降低 CPU 对 LCD 的频繁打断，提高系统实时性。
 */
static void ST7789_AppendRectCommand(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                                    uint16_t color)
{
  ST7789_FrameCommand_t *command = NULL;  // 中文说明：用于记录或传递command相关数据的变量

  if (g_frame_command_count >= ST7789_FRAME_COMMAND_CAPACITY)
  {
    Error_Handler();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  command = &g_frame_commands[g_frame_command_count++];  // 中文说明：用于记录或传递command相关数据的变量
  command->type = ST7789_FRAME_COMMAND_RECT;  // 中文说明：用于记录或传递type相关数据的变量
  command->x = x;  // 中文说明：用于记录或传递x相关数据的变量
  command->y = y;  // 中文说明：用于记录或传递y相关数据的变量
  command->data.rect.w = w;  // 中文说明：用于记录或传递w相关数据的变量
  command->data.rect.h = h;  // 中文说明：用于记录或传递h相关数据的变量
  command->data.rect.color = color;  // 中文说明：用于记录或传递color相关数据的变量
}

/*
 * ST7789_AppendTextCommand
 * ------------------------------------------------------------
 * 将文本绘制请求加入当前帧缓存。
 *
 * 它会顺序记录：
 *   - 文字的位置；
 *   - 前景/背景色；
 *   - 缩放尺寸；
 *   - 字符串内容。
 *
 * 不在此函数中直接输出字模，而是把文本作为一条“绘图命令”保存，
 * 等待 ST7789_Task() 或 EndFrame 流程统一渲染。这样处理后，多个文
 * 本和图形对象可以被按顺序组合成一帧，而非逐个立刻写入屏幕。
 */
static void ST7789_AppendTextCommand(uint16_t x, uint16_t y, const char *str,
                                    uint16_t fg_color, uint16_t bg_color,
                                    uint8_t scale)
{
  ST7789_FrameCommand_t *command = NULL;  // 中文说明：用于记录或传递command相关数据的变量
  size_t text_length = 0U;  // 中文说明：用于记录或传递text length相关数据的变量

  if (g_frame_command_count >= ST7789_FRAME_COMMAND_CAPACITY)
  {
    Error_Handler();
  }

  text_length = strlen(str);
  if (text_length >= ST7789_FRAME_TEXT_CAPACITY)
  {
    Error_Handler();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  command = &g_frame_commands[g_frame_command_count++];  // 中文说明：用于记录或传递command相关数据的变量
  command->type = ST7789_FRAME_COMMAND_TEXT;  // 中文说明：用于记录或传递type相关数据的变量
  command->x = x;  // 中文说明：用于记录或传递x相关数据的变量
  command->y = y;  // 中文说明：用于记录或传递y相关数据的变量
  command->data.text.fg_color = fg_color;  // 中文说明：用于记录或传递fg color相关数据的变量
  command->data.text.bg_color = bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
  command->data.text.scale = scale;  // 中文说明：用于记录或传递scale相关数据的变量
  memcpy(command->data.text.text, str, text_length + 1U);
}

/* 将静态 48x48 位图作为帧命令排队，由帧渲染任务逐行合成。 */
static void ST7789_AppendBitmap48Command(uint16_t x, uint16_t y,
                                        const uint64_t *rows,
                                        uint16_t fg_color, uint16_t bg_color)
{
  ST7789_FrameCommand_t *command = NULL;  // 中文说明：用于记录或传递command相关数据的变量

  if (g_frame_command_count >= ST7789_FRAME_COMMAND_CAPACITY)
  {
    Error_Handler();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  command = &g_frame_commands[g_frame_command_count++];  // 中文说明：用于记录或传递command相关数据的变量
  command->type = ST7789_FRAME_COMMAND_BITMAP48;  // 中文说明：用于记录或传递type相关数据的变量
  command->x = x;  // 中文说明：用于记录或传递x相关数据的变量
  command->y = y;  // 中文说明：用于记录或传递y相关数据的变量
  command->data.bitmap48.fg_color = fg_color;  // 中文说明：用于记录或传递fg color相关数据的变量
  command->data.bitmap48.bg_color = bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
  command->data.bitmap48.rows = rows;  // 中文说明：用于记录或传递rows相关数据的变量
}

/*
 * ST7789_TransmitDma
 * ------------------------------------------------------------
 * 通过 SPI DMA 发送一段原始像素数据。
 *
 * 它的关键职责是：
 *   - 使用 HAL_SPI_Transmit_DMA() 触发真正的数据传输；
 *   - 轮询等待 SPI 结束；
 *   - 超时后中止传输并调用 Error_Handler()；
 *   - 若底层错误码不为 NONE，则立刻报错。
 *
 * 这一层封装的意义在于，将显示控制器的 DMA 访问封装起来，避免
 * 其余绘图逻辑需要了解 SPI 状态机和错误处理细节。
 */
static void ST7789_TransmitDma(uint8_t *data, uint16_t len)
{
  uint32_t start_tick = HAL_GetTick();

  if (HAL_SPI_Transmit_DMA(&hspi1, data, len) != HAL_OK)
  {
    Error_Handler();
  }

  while (HAL_SPI_GetState(&hspi1) == HAL_SPI_STATE_BUSY_TX)
  {
    if ((uint32_t)(HAL_GetTick() - start_tick) >= 100U)
    {
      (void)HAL_SPI_Abort(&hspi1);
      Error_Handler();
    }
  }

  if (hspi1.ErrorCode != HAL_SPI_ERROR_NONE)
  {
    Error_Handler();
  }
}

static void ST7789_StartFrameDma(uint8_t *data, uint16_t len)
{
  if (HAL_SPI_Transmit_DMA(&hspi1, data, len) != HAL_OK)
  {
    Error_Handler();
  }
}

typedef struct
{
  uint16_t codepoint;  // 中文说明：用于记录或传递codepoint相关数据的变量
  uint16_t rows[ST7789_CJK_HEIGHT];  // 中文说明：用于记录或传递rows相关数据的变量
  uint8_t reverse_rows;  // 中文说明：用于记录或传递reverse rows相关数据的变量
} ST7789_CjkGlyph_t;  // 中文说明：中日韩字符字形结构

static const ST7789_CjkGlyph_t g_cjk_font[] =
{
  {0x70B9U, {0x6000U, 0xE767U, 0x766EU, 0x36EEU, 0x304CU, 0x1FF8U, 0x1FF8U, 0x1818U, 0x1FF8U, 0x1FF8U, 0x0380U, 0x03FCU, 0x03FEU, 0x03FCU, 0x0380U, 0x0100U}, 1U},
  {0x710AU, {0x0070U, 0xE070U, 0x7070U, 0x73FFU, 0x3FFFU, 0x3E72U, 0x3FFEU, 0xFBFEU, 0xF9FCU, 0x79FEU, 0x7FFEU, 0x7FFEU, 0x1D8EU, 0x39FEU, 0x39FCU, 0x1000U}, 1U},
  {0x673AU, {0x1E00U, 0x3F1EU, 0x3F1FU, 0x1B9FU, 0xFB9AU, 0xF998U, 0x7F98U, 0x7F98U, 0x3D98U, 0x3998U, 0xFF98U, 0x7F98U, 0x19F8U, 0x19F8U, 0x39F8U, 0x0000U}, 1U},
  {0x8D85U, {0x007CU, 0x67FEU, 0x7FFEU, 0x7CFEU, 0x7CFEU, 0x7FCEU, 0x3FCEU, 0x3CFEU, 0x7FDCU, 0x7FFCU, 0x0C6EU, 0x7F7EU, 0x3FFEU, 0x0CFEU, 0x0C00U, 0x0000U}, 1U},
  {0x7EA7U, {0x05C6U, 0x4FEEU, 0x7FFEU, 0x7F38U, 0x03B8U, 0x7FFCU, 0x7DECU, 0x39EEU, 0x7DFEU, 0xFDBEU, 0x7F98U, 0x3798U, 0x3BFCU, 0x3BFCU, 0x1BFCU, 0x0000U}, 1U},
  {0x51B2U, {0x0070U, 0x0060U, 0x7060U, 0x7060U, 0x7666U, 0x3FFEU, 0x3FFEU, 0x1F66U, 0x1766U, 0x1766U, 0x3FFEU, 0x3FFEU, 0x73FEU, 0x7060U, 0x0070U, 0x0020U}, 1U},
  {0x529FU, {0x0618U, 0x071EU, 0x679EU, 0x7DC6U, 0x7FE6U, 0x1FE6U, 0x18E6U, 0x1866U, 0x1866U, 0x1866U, 0x19FFU, 0x7FFEU, 0x7E70U, 0x7E70U, 0x0070U, 0x0070U}, 1U},
  {0x5355U, {0x0180U, 0x0180U, 0x0180U, 0x7FFEU, 0x7FFEU, 0x1FF8U, 0x3FFCU, 0x399CU, 0x3FFCU, 0x3FFCU, 0x3FFCU, 0x3FFCU, 0x0660U, 0x0F70U, 0x0E78U, 0x0420U}, 1U},
  {0x538BU, {0x2000U, 0x6FFEU, 0x7FFFU, 0x7EEEU, 0x30CCU, 0x30DCU, 0x38D8U, 0x3FFCU, 0x3FFCU, 0x3CE0U, 0x38C0U, 0x38E0U, 0x3FFEU, 0x3FFEU, 0x1FFEU, 0x0000U}, 1U},
  {0x53C2U, {0x3E00U, 0x3F80U, 0x1FE0U, 0x1FF0U, 0x0FF8U, 0x7FFEU, 0x7FFFU, 0x3FFCU, 0x7FFEU, 0x7FFEU, 0x1FD8U, 0x3FFCU, 0x1E78U, 0x0F70U, 0x0780U, 0x0300U}, 1U},
  {0x53DCU, {0x700EU, 0xFE7FU, 0x3FFEU, 0x07E0U, 0x0E70U, 0x3FF8U, 0x7FFEU, 0x7E3EU, 0x1FF8U, 0x3BF8U, 0x3DBCU, 0x71CEU, 0x7FFEU, 0x7FFEU, 0x0380U, 0x0180U}, 1U},
  {0x5F85U, {0x3838U, 0x3878U, 0x3998U, 0x3998U, 0x3B98U, 0x7FFEU, 0xFFFFU, 0x7818U, 0x3FFFU, 0x1FFFU, 0x7C60U, 0x7BFEU, 0x3BFEU, 0x1F7CU, 0x1C60U, 0x0060U}, 1U},
  {0x603BU, {0x0380U, 0x6FF0U, 0x6FFEU, 0x6CBFU, 0x7DDEU, 0x7FDCU, 0x0380U, 0x3FF8U, 0x3838U, 0x3818U, 0x3FF8U, 0x3FF8U, 0x0EE0U, 0x1E70U, 0x1C70U, 0x0020U}, 1U},
  {0x6570U, {0x0000U, 0x79C6U, 0x7FFFU, 0x1FFEU, 0x3F38U, 0x7F38U, 0x7FBCU, 0x7CFCU, 0xFFFCU, 0x3FECU, 0x7FFEU, 0x7FFEU, 0x3F7EU, 0x3FB0U, 0x3FB8U, 0x0000U}, 1U},
  {0x6B21U, {0x0C06U, 0x3E0EU, 0x6F1EU, 0x73B8U, 0x71F0U, 0x39E0U, 0x38E0U, 0x18C0U, 0x0EECU, 0x1EECU, 0x3FFEU, 0x73FEU, 0x7380U, 0x6380U, 0x01C0U, 0x0100U}, 1U},
  {0x6D41U, {0x084CU, 0x7CDEU, 0x7EDFU, 0x76DAU, 0x37D8U, 0x33D8U, 0x33D8U, 0x07D8U, 0x37FEU, 0xFFFCU, 0x63F8U, 0x1FFEU, 0x3FFEU, 0x7FFEU, 0x30E0U, 0x0060U}, 1U},
  {0x672AU, {0x0180U, 0x6186U, 0x718EU, 0x79BEU, 0x1DB8U, 0x0FF0U, 0x07E0U, 0x7FFEU, 0x7FFEU, 0x0180U, 0x3FF8U, 0x3FFCU, 0x3FFCU, 0x0180U, 0x0180U, 0x0180U}, 1U},
  {0x7387U, {0x0180U, 0x0180U, 0x0180U, 0x7FFEU, 0x7FFEU, 0x27A4U, 0x7FFEU, 0x3FFCU, 0x1FD8U, 0x3FFCU, 0x3FFEU, 0x33CCU, 0x7FFEU, 0x7FFEU, 0x0180U, 0x0180U}, 1U},
  {0x7535U, {0x03FCU, 0x03FEU, 0x6306U, 0x673CU, 0x7FF8U, 0x7FF8U, 0x6338U, 0x7FF8U, 0x7FF8U, 0x6338U, 0x7FF8U, 0x7FF8U, 0x0300U, 0x0700U, 0x0300U, 0x0000U}, 1U},
  {0x7B49U, {0x0060U, 0x06F0U, 0x0770U, 0x0E30U, 0x3FFEU, 0x3FFCU, 0x7FFEU, 0x7FFEU, 0x1FFCU, 0x1FF8U, 0x67D8U, 0x7FDAU, 0x3FFEU, 0x1FFEU, 0x1C70U, 0x0860U}, 1U},
  {0x8109U, {0x0060U, 0xDCF0U, 0xFF76U, 0x6FB6U, 0x6FBEU, 0x7DFCU, 0x7DF8U, 0x7FF8U, 0x6FFCU, 0x7E3EU, 0x7DF6U, 0x6FF0U, 0x7E38U, 0x7E78U, 0x3CF0U, 0x0040U}, 1U},
  {0x83DCU, {0x0180U, 0x718EU, 0x79BEU, 0x1DBCU, 0x0FF0U, 0x7FFEU, 0x7FFEU, 0x1DB0U, 0x1BB8U, 0x3FFCU, 0x3FFCU, 0x066CU, 0x7FFEU, 0x7FFEU, 0x0660U, 0x0000U}, 1U},
  {0x95F4U, {0x601CU, 0x701EU, 0x700EU, 0x77EEU, 0x77EEU, 0x766EU, 0x77EEU, 0x77EEU, 0x766EU, 0x77EEU, 0x77EEU, 0x780EU, 0x0DFEU, 0x1DFEU, 0x19FCU, 0x0000U}, 1U},
  {0x9694U, {0x620CU, 0x637EU, 0x636EU, 0x73FEU, 0x7FFEU, 0x7FFEU, 0x6FFEU, 0x7FFEU, 0x79FCU, 0x79FCU, 0x79FCU, 0x7DFCU, 0x6FFEU, 0x7FFEU, 0x7FFEU, 0x0000U}, 1U},
  {0x89E6U, {0x4202U, 0xFFFFU, 0x6FFEU, 0x6F3EU, 0x7F3EU, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x7FF6U, 0x7FF6U, 0xFFFEU, 0x7EFEU, 0x7E30U, 0x3E30U, 0x1838U, 0x0000U}, 1U},
  {0x53D1U, {0x1C00U, 0x1F3EU, 0x7FFFU, 0xF1F0U, 0x7BF0U, 0x3F70U, 0x1E38U, 0x0FF8U, 0x07F8U, 0x3F04U, 0x3FFEU, 0x3FFEU, 0x3BBCU, 0x1FB8U, 0x19F0U, 0x0000U}, 1U},
  {0x65F6U, {0x0038U, 0x6078U, 0x6678U, 0x7E18U, 0x7E18U, 0x66D8U, 0x66D8U, 0x7FD8U, 0x7FD8U, 0x6F1EU, 0x67FEU, 0x6FFEU, 0x7E18U, 0x7E18U, 0x001CU, 0x0008U}, 1U},
  {0x5BB9U, {0x1C18U, 0x1FF8U, 0x1FF8U, 0x1C38U, 0x7FF8U, 0xFFFEU, 0x7E7FU, 0x0FF8U, 0x3FDCU, 0x3FBCU, 0x7F7EU, 0x766EU, 0x7FFEU, 0x3FFEU, 0x0180U, 0x0180U}, 1U},
  {0x4E32U, {0x0180U, 0x0180U, 0x3184U, 0x7FFEU, 0x3FFEU, 0x718EU, 0x7FFEU, 0x3FFCU, 0x1FF8U, 0x3FFCU, 0x319CU, 0x3FFCU, 0x3FFCU, 0x3FF8U, 0x0180U, 0x0180U}, 1U},
  {0x4F53U, {0x3060U, 0x3060U, 0x3060U, 0x3FFEU, 0x3FFFU, 0x3F6EU, 0x777CU, 0xF3F8U, 0xF3F8U, 0x71F0U, 0x7FFEU, 0x3FFEU, 0x3860U, 0x3860U, 0x1C60U, 0x1060U}, 1U},
  {0x5747U, {0x001CU, 0x003EU, 0x701EU, 0x7DC6U, 0x7FF6U, 0x1EFEU, 0x183EU, 0x1976U, 0x1BE6U, 0x7FE6U, 0x7FFEU, 0x19FEU, 0x18FEU, 0x18E0U, 0x18E0U, 0x0000U}, 1U},
  {0x8861U, {0x301CU, 0x3E7EU, 0x3FEEU, 0x33CEU, 0x3FFEU, 0x3FFEU, 0xF7EEU, 0xF7EEU, 0x77FEU, 0x3FFFU, 0x7FF0U, 0x7FC0U, 0x7FFEU, 0x3FFEU, 0x1B80U, 0x0000U}, 1U},
  {0x5F00U, {0x3070U, 0x7870U, 0x3870U, 0x1C70U, 0x0E70U, 0x0E70U, 0x7FFEU, 0xFFFEU, 0x7FFEU, 0x0670U, 0x0670U, 0x0670U, 0x3FFCU, 0x7FFEU, 0x2004U, 0x0000U}, 1U},
  {0x5173U, {0x7006U, 0xF81EU, 0x7E3EU, 0x0E78U, 0x07E0U, 0x03C0U, 0x7FFEU, 0x7FFEU, 0x0180U, 0x0180U, 0x3FFEU, 0x3FFCU, 0x0760U, 0x0E70U, 0x0E78U, 0x0420U}, 1U},
  {0x4EAEU, {0x2000U, 0x787CU, 0x7CFEU, 0x0CE6U, 0x0FE4U, 0x6FECU, 0x7FFEU, 0x7FFEU, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1FF0U, 0x7FFEU, 0x7FFEU, 0x0380U, 0x0180U}, 1U},
  {0x5EA6U, {0x2C06U, 0xFFFEU, 0x7FFEU, 0x71F0U, 0x73F8U, 0x3FF8U, 0x3FF8U, 0x33F0U, 0x33F0U, 0x3FFEU, 0x3FFEU, 0x333CU, 0x3FFEU, 0x3FFEU, 0x0180U, 0x0080U}, 1U},
  {0x4FDDU, {0x1060U, 0x3C62U, 0x3E67U, 0x3F7FU, 0x33FCU, 0x31F8U, 0x3FFEU, 0xFFFEU, 0xF060U, 0x73FCU, 0x33FCU, 0x3B0CU, 0x3B0CU, 0x1BFCU, 0x1FFCU, 0x0000U}, 1U},
  {0x5B58U, {0x0CE0U, 0x0CF0U, 0x0C70U, 0x0C30U, 0x0E32U, 0x6FFFU, 0xFFFEU, 0x7C38U, 0x3FFEU, 0x0FFEU, 0x0E00U, 0x7FFEU, 0x7FFEU, 0x2384U, 0x03C0U, 0x0100U}, 1U},
  {0x9000U, {0x2000U, 0x67FEU, 0x7FFEU, 0x3F8CU, 0x37DEU, 0x37FCU, 0x33FCU, 0x33FEU, 0x7BFCU, 0x73FCU, 0x03FCU, 0x3BFCU, 0x3B0CU, 0x33FCU, 0x33FCU, 0x0000U}, 1U},
  {0x51FAU, {0x000CU, 0x3FFCU, 0x3FFCU, 0x319CU, 0x318CU, 0x318CU, 0x318CU, 0x119CU, 0x3FFCU, 0x3FFCU, 0x399CU, 0x399CU, 0x399CU, 0x398CU, 0x0180U, 0x0000U}, 1U},
  {0x5145U, {0x2000U, 0x707EU, 0x7CFEU, 0x1CE7U, 0x0EE6U, 0x0EE0U, 0x0EE8U, 0x3FFCU, 0x3FFCU, 0x1E78U, 0x0770U, 0x7FFEU, 0x7FFEU, 0x638CU, 0x0380U, 0x0100U}, 1U},
  {0x5DEEU, {0x0000U, 0x1FFEU, 0x7FFEU, 0x70C0U, 0x3FFCU, 0x1FFCU, 0x3FFEU, 0x7FFEU, 0x3B0EU, 0x3FFCU, 0x1FFCU, 0x3FFEU, 0x3FFEU, 0x0770U, 0x0E70U, 0x0020U}, 1U},
  {0x8010U, {0x0018U, 0x63BCU, 0x7B9CU, 0x7F8CU, 0x7F8CU, 0x7FBCU, 0x7FBCU, 0x7FFCU, 0x7FECU, 0x7FCCU, 0x7FFFU, 0x0C7EU, 0xFF8CU, 0xFFCCU, 0x7F8CU, 0x000CU}, 1U},
  {0x4E0DU, {0x0180U, 0x0180U, 0x0180U, 0x0180U, 0x7186U, 0x798FU, 0x3D9EU, 0x1FBCU, 0x07F8U, 0x03B0U, 0x01C0U, 0x01C0U, 0x7FFFU, 0x7FFFU, 0x2006U, 0x0000U}, 1U},
  {0x4E0EU, {0x0070U, 0x0078U, 0x007CU, 0x001CU, 0x7FECU, 0x7FECU, 0x000CU, 0x0FFCU, 0x1FFCU, 0x1C00U, 0x1C00U, 0x1FFEU, 0x1FFEU, 0x1C00U, 0x1C00U, 0x0000U}, 1U},
  {0x4E2DU, {0x0180U, 0x0180U, 0x0180U, 0x0180U, 0x3184U, 0x3FFCU, 0x3FFCU, 0x318CU, 0x318CU, 0x318CU, 0x3FFCU, 0x3FFCU, 0x0180U, 0x0180U, 0x0180U, 0x0180U}, 1U},
  {0x4E8EU, {0x0780U, 0x0780U, 0x0780U, 0x0180U, 0x0180U, 0x0180U, 0x0180U, 0x7FFEU, 0x7FFEU, 0x0180U, 0x0180U, 0x0180U, 0x3FFCU, 0x3FFCU, 0x3FF8U, 0x0000U}, 1U},
  {0x4ED1U, {0x03E0U, 0x0FF8U, 0x0FFCU, 0x0C1CU, 0x0E08U, 0x0F80U, 0x0FF0U, 0xECF8U, 0xFE3EU, 0x3C1FU, 0x1E7CU, 0x0EF0U, 0x07E0U, 0x03C0U, 0x0380U, 0x0100U}, 1U},
  {0x4F4EU, {0x3200U, 0x3F7EU, 0x3FFFU, 0x3BFFU, 0x3BD8U, 0x3B38U, 0x7B30U, 0xFBFEU, 0xFBFEU, 0x7B70U, 0x3B30U, 0x3BF0U, 0x1BFCU, 0x1FFCU, 0x1C1CU, 0x0000U}, 1U},
  {0x5148U, {0x2000U, 0x78FEU, 0x7CFEU, 0x1EE6U, 0x0EE4U, 0x06E0U, 0x06E0U, 0x7FFEU, 0x7FFEU, 0x31C0U, 0x3FFCU, 0x3FFCU, 0x1FFCU, 0x1DC0U, 0x1DC0U, 0x01C0U}, 1U},
  {0x5165U, {0x0000U, 0x6006U, 0x701EU, 0x381EU, 0x1C38U, 0x0E70U, 0x0E70U, 0x0760U, 0x03E0U, 0x03C0U, 0x03C0U, 0x0380U, 0x0380U, 0x0700U, 0x0600U, 0x0000U}, 1U},
  {0x5168U, {0x7FFEU, 0x7FFEU, 0x0180U, 0x0180U, 0x1FF8U, 0x1FF8U, 0x0180U, 0x7FFEU, 0xFFFFU, 0x3C3EU, 0x0E78U, 0x07E0U, 0x07C0U, 0x03C0U, 0x0180U, 0x0000U}, 1U},
  {0x5185U, {0x1018U, 0x303CU, 0x301CU, 0x300CU, 0x3C3CU, 0x3E7CU, 0x37FCU, 0x33ECU, 0x338CU, 0x338CU, 0x3FFCU, 0x3FFCU, 0x0180U, 0x0180U, 0x01C0U, 0x0000U}, 1U},
  {0x5199U, {0x0070U, 0x0078U, 0x003CU, 0x7FFCU, 0x7FECU, 0x000CU, 0x0FFCU, 0x0FFCU, 0x0C00U, 0x0FF8U, 0x7FFCU, 0x7E0EU, 0x7FFEU, 0x7FFEU, 0x3FFCU, 0x0000U}, 1U},
  {0x51C6U, {0x0300U, 0x03FEU, 0x63FFU, 0x73FEU, 0x7330U, 0x33FEU, 0x3BFCU, 0x1FFCU, 0x1FFEU, 0x0FFCU, 0x3FFEU, 0x7FFEU, 0x73FEU, 0x63B8U, 0x03B0U, 0x0100U}, 1U},
  {0x51FBU, {0x001CU, 0x3FFCU, 0x3FFCU, 0x399CU, 0x399CU, 0x399CU, 0x398CU, 0x7FFEU, 0xFFFFU, 0x0180U, 0x0180U, 0x3FFCU, 0x3FFCU, 0x0180U, 0x0180U, 0x0180U}, 1U},
  {0x5206U, {0x30E0U, 0x78F0U, 0x3CF0U, 0x1E30U, 0x0E38U, 0x0738U, 0x0738U, 0xFFFEU, 0x7FFFU, 0x381EU, 0x1C38U, 0x1C70U, 0x0E70U, 0x0F60U, 0x07E0U, 0x0000U}, 1U},
  {0x53D6U, {0x0380U, 0x07C6U, 0xFFFFU, 0xFFFEU, 0x3FB8U, 0x3778U, 0x3F78U, 0x3F7CU, 0x377CU, 0x3F6CU, 0x3FECU, 0x37FCU, 0x7FFEU, 0xFFFCU, 0x7F00U, 0x0000U}, 1U},
  {0x53EFU, {0x0000U, 0x0070U, 0x00F8U, 0x00F8U, 0x3818U, 0x39D8U, 0x3FD8U, 0x3FD8U, 0x39D8U, 0x39D8U, 0x3FD8U, 0x3F98U, 0x0018U, 0x7FFEU, 0x7FFEU, 0x0000U}, 1U},
  {0x5404U, {0x0C18U, 0x1FF8U, 0x1FF8U, 0x0C18U, 0x1C18U, 0x5FF8U, 0x7FFEU, 0xFFFFU, 0x07F8U, 0x33E0U, 0x3F70U, 0x1E38U, 0x0FFCU, 0x0FFCU, 0x0700U, 0x0600U}, 1U},
  {0x540EU, {0x060CU, 0x660CU, 0x77FCU, 0x77FCU, 0x360CU, 0x3E1CU, 0x3FFCU, 0x3FF8U, 0x3800U, 0x3FFFU, 0x3FFEU, 0x3800U, 0x3FE0U, 0x3FFCU, 0x01FCU, 0x0000U}, 1U},
  {0x548CU, {0x0C00U, 0x0C00U, 0x0C66U, 0x6C66U, 0x7D7EU, 0x7FFEU, 0x3FE6U, 0x1F66U, 0x1E66U, 0x7FE6U, 0x3FE6U, 0x0C7EU, 0x3C7EU, 0x7FFEU, 0x1F00U, 0x0000U}, 1U},
  {0x5668U, {0x1240U, 0x3FFCU, 0x3FFCU, 0x37CCU, 0x3FFCU, 0x7FFEU, 0x7E7EU, 0x3FFEU, 0x7FFEU, 0x7FFCU, 0x3FFCU, 0x3FFCU, 0x33CCU, 0x3FFCU, 0x3FFCU, 0x0000U}, 1U},
  {0x56DEU, {0x0000U, 0x700EU, 0x3FFCU, 0x3FFCU, 0x300CU, 0x37ECU, 0x37ECU, 0x366CU, 0x366CU, 0x37ECU, 0x37ECU, 0x300CU, 0x3FFCU, 0x3FFCU, 0x0000U, 0x0000U}, 1U},
  {0x57FAU, {0x0000U, 0x3FFEU, 0x3FFCU, 0x77F6U, 0x7FFEU, 0x1DFCU, 0x7FFEU, 0x7FFEU, 0x0FF0U, 0x0FF0U, 0x0FF0U, 0x0FF0U, 0x7FFEU, 0x3FFEU, 0x0C38U, 0x0010U}, 1U},
  {0x5907U, {0x1808U, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1998U, 0x7FF8U, 0xFFFEU, 0x7FFFU, 0x37E0U, 0x3FF0U, 0x3E78U, 0x1FF8U, 0x0FF8U, 0x0700U, 0x0600U}, 1U},
  {0x5931U, {0x2000U, 0x781EU, 0x7C3EU, 0x1E7EU, 0x07E0U, 0x03C0U, 0x73CCU, 0x7FFEU, 0x7FFEU, 0x7180U, 0x3FFCU, 0x3FFCU, 0x1DDCU, 0x1D80U, 0x19C0U, 0x0180U}, 1U},
  {0x59CBU, {0x218CU, 0xF18CU, 0x77FCU, 0x3FFCU, 0x3F8CU, 0x7D8CU, 0x7DFCU, 0x7CFCU, 0x7FFEU, 0x3FFFU, 0xFFDEU, 0x7EDCU, 0x38E8U, 0x3860U, 0x3870U, 0x0060U}, 1U},
  {0x5B89U, {0x300CU, 0x7E1EU, 0x7FFCU, 0x03F0U, 0x1FE0U, 0x1E70U, 0x0E70U, 0x7FFEU, 0x7FFEU, 0x2304U, 0x730EU, 0x7FFEU, 0x7FFEU, 0x2184U, 0x0380U, 0x0180U}, 1U},
  {0x5B8CU, {0x2000U, 0x787CU, 0x7CFEU, 0x0EEEU, 0x06E4U, 0x06E0U, 0x7FFEU, 0x7FFEU, 0x0000U, 0x2FF0U, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x01C0U, 0x0180U}, 1U},
  {0x5C06U, {0x0C38U, 0x1C38U, 0x6CFCU, 0xECDCU, 0x6DDCU, 0x7FFEU, 0x3FFFU, 0x3FFCU, 0x2DFCU, 0x3E78U, 0x7FFCU, 0x6FFEU, 0x6DFEU, 0x0DFEU, 0x0CE0U, 0x0040U}, 1U},
  {0x5DF2U, {0x0000U, 0x1FF8U, 0x3FFCU, 0x381EU, 0x300EU, 0x3000U, 0x3010U, 0x3FF8U, 0x3FF8U, 0x3FF8U, 0x3818U, 0x0018U, 0x7FF8U, 0x7FF8U, 0x3FF8U, 0x0000U}, 1U},
  {0x5E38U, {0x0180U, 0x31B8U, 0x31BCU, 0x319CU, 0x3FFCU, 0x3FF8U, 0x0FF0U, 0x1FF8U, 0x7FFCU, 0x7FF6U, 0x7FFEU, 0x7FFEU, 0x7DFEU, 0x1DB8U, 0x1998U, 0x0000U}, 1U},
  {0x5E93U, {0x2060U, 0xE060U, 0x7060U, 0x7FFFU, 0x3FFFU, 0x3660U, 0x37FEU, 0x3FFCU, 0x3B70U, 0x3FFEU, 0x3FFEU, 0x39C6U, 0x3FFFU, 0x3FFFU, 0x00C0U, 0x00C0U}, 1U},
  {0x5F02U, {0x3030U, 0x7830U, 0x3C30U, 0x0E30U, 0x7FFEU, 0xFFFFU, 0x0E30U, 0x1FFCU, 0x3FFEU, 0x3806U, 0x3FFCU, 0x3FFCU, 0x381CU, 0x3FFCU, 0x1FF8U, 0x0000U}, 1U},
  {0x5FD9U, {0x1800U, 0x1CFEU, 0x18FEU, 0x18C0U, 0x18C0U, 0x18C0U, 0x78C0U, 0x7AC0U, 0x7FC0U, 0x7FC0U, 0x7FFEU, 0x1FFFU, 0x1838U, 0x1C38U, 0x1C30U, 0x0010U}, 1U},
  {0x6052U, {0x1800U, 0x3FFFU, 0x3FFFU, 0x1800U, 0x19FEU, 0x19FEU, 0x798EU, 0xF9FEU, 0xFFFEU, 0x7FFEU, 0x7FFEU, 0x7DFCU, 0x1BFEU, 0x3BFFU, 0x3BFEU, 0x0000U}, 1U},
  {0x6210U, {0x0106U, 0xE39EU, 0x67FFU, 0x7FFEU, 0x7F70U, 0x3378U, 0x3378U, 0x3FF8U, 0x3FFCU, 0x30DCU, 0x3FFEU, 0x3FFEU, 0x3FFCU, 0x00DCU, 0x00F8U, 0x00C0U}, 1U},
  {0x6216U, {0x0104U, 0x63DEU, 0x7FFEU, 0x7FFEU, 0x3370U, 0x3F78U, 0x3F78U, 0x33F8U, 0x3FDCU, 0x3FDCU, 0x20C4U, 0x7FFEU, 0x7FFEU, 0x00DCU, 0x00D8U, 0x00C0U}, 1U},
  {0x62A4U, {0x3600U, 0x3F00U, 0x3F80U, 0x1B80U, 0x1980U, 0x7986U, 0x7FFEU, 0x7FFEU, 0x1FC6U, 0x1FC6U, 0x7FFEU, 0x7FFEU, 0x18FEU, 0x1838U, 0x1C30U, 0x0030U}, 1U},
  {0x62E9U, {0x6060U, 0x7060U, 0x7860U, 0x3FFEU, 0x3BFEU, 0x3BFCU, 0xFBFCU, 0xFFFEU, 0x3FFFU, 0x38FEU, 0x7EF8U, 0x7FD8U, 0x3B9CU, 0x3BFCU, 0x3BFCU, 0x1800U}, 1U},
  {0x6309U, {0x7202U, 0x7FCFU, 0x7FFEU, 0x18FCU, 0x19F8U, 0xF9D8U, 0xFDDCU, 0x3FFFU, 0x1FFEU, 0x1B76U, 0x7F76U, 0x7FFEU, 0x1BFEU, 0x1870U, 0x1870U, 0x0020U}, 1U},
  {0x63A5U, {0x3206U, 0x7FDEU, 0x3BFEU, 0x19F8U, 0x19F8U, 0x7FFEU, 0xFFFFU, 0x3CE0U, 0x1FFEU, 0x1BFEU, 0x7DD8U, 0x7FFEU, 0x1BFEU, 0x3BFEU, 0x1870U, 0x0020U}, 1U},
  {0x653EU, {0x0882U, 0xEFEEU, 0x7FFFU, 0x7778U, 0x3778U, 0x3778U, 0x3FF8U, 0x3FFCU, 0x3FDCU, 0x39DCU, 0x7FFEU, 0xFFFEU, 0x5CE2U, 0x1C60U, 0x1C70U, 0x0040U}, 1U},
  {0x6545U, {0x0306U, 0x67CFU, 0x7FFFU, 0x7EFCU, 0x6670U, 0x6678U, 0x7EF8U, 0x7FD8U, 0x1BD8U, 0x19DCU, 0xFFFEU, 0xFFFEU, 0x18E0U, 0x18E0U, 0x1C70U, 0x0040U}, 1U},
  {0x6548U, {0x0386U, 0xE3CEU, 0x73FFU, 0x3F7CU, 0x1E38U, 0x1E78U, 0x7E7CU, 0xF77CU, 0x73FCU, 0x3FCCU, 0x3FFEU, 0x7FFFU, 0x7FFEU, 0x0E70U, 0x0C70U, 0x0C20U}, 1U},
  {0x65CBU, {0x420EU, 0xFF3FU, 0xFFFFU, 0x7FF0U, 0x7FF0U, 0x3FBCU, 0x3FFEU, 0x3FF4U, 0x3E3EU, 0x33FEU, 0x7FFEU, 0x7FFEU, 0x7FFFU, 0x1CFEU, 0x1CE0U, 0x0840U}, 1U},
  {0x65E0U, {0x0000U, 0x707CU, 0x78FEU, 0x3CE6U, 0x0EC6U, 0x06C0U, 0x07C0U, 0x07E0U, 0x7FFEU, 0x7FFEU, 0x0380U, 0x0380U, 0x1FFCU, 0x3FFCU, 0x1FF8U, 0x0000U}, 1U},
  {0x67E5U, {0x0000U, 0x7FFEU, 0x7FFEU, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x7FF8U, 0xFFFEU, 0x3DBFU, 0x1FF8U, 0x0FE4U, 0x7FFEU, 0x7FFEU, 0x0180U, 0x0100U}, 1U},
  {0x6807U, {0x10E0U, 0x18F0U, 0x1FF2U, 0x1F77U, 0x7BF7U, 0xFFFEU, 0x7FFCU, 0x7F78U, 0x3FFEU, 0x3BFEU, 0xFF02U, 0x7E00U, 0x19FCU, 0x19FCU, 0x19FCU, 0x1800U}, 1U},
  {0x6821U, {0x1E06U, 0x1F9EU, 0x1FFFU, 0x18F8U, 0x78F0U, 0xFCF8U, 0x7FD8U, 0x7F9EU, 0x3F8EU, 0x39DEU, 0x7CD8U, 0x7FFEU, 0x1BFEU, 0x1B7EU, 0x1870U, 0x1820U}, 1U},
  {0x6837U, {0x1830U, 0x1870U, 0x1870U, 0x5BFFU, 0xFBFFU, 0xFBFEU, 0x7E30U, 0x3FFEU, 0x3DFEU, 0x3830U, 0xFFFEU, 0x7FFEU, 0x19FEU, 0x18DCU, 0x19DCU, 0x0008U}, 1U},
  {0x68C0U, {0x1800U, 0x3FFEU, 0x3FFEU, 0x3998U, 0x79F8U, 0xF9FCU, 0x7FECU, 0x7F6EU, 0x3FF6U, 0x3FFFU, 0x7F9EU, 0x7FF8U, 0x38F0U, 0x38F0U, 0x3860U, 0x1040U}, 1U},
  {0x6B62U, {0x0000U, 0x7FFEU, 0xFFFFU, 0x59C6U, 0x19C0U, 0x19C0U, 0x19C0U, 0x19C0U, 0x19FCU, 0x19FCU, 0x19C8U, 0x19C0U, 0x01C0U, 0x01C0U, 0x01C0U, 0x0000U}, 1U},
  {0x6CD5U, {0x2204U, 0x67FEU, 0x77FEU, 0x739CU, 0x31B8U, 0x39F0U, 0x30E0U, 0x1FFFU, 0x7FFEU, 0x70E0U, 0x42E4U, 0x1FFEU, 0x3FFCU, 0x78E0U, 0x30E0U, 0x0060U}, 1U},
  {0x6D4BU, {0x200CU, 0x7C7EU, 0x7E7EU, 0x77E6U, 0x37DEU, 0x3FFEU, 0x3FFEU, 0x0FFEU, 0x7FFEU, 0x7FFEU, 0x6FFEU, 0x1DFEU, 0x3FFEU, 0x7FFEU, 0x3046U, 0x0000U}, 1U},
  {0x6D88U, {0x031CU, 0x731CU, 0x731CU, 0x33FCU, 0x3BFCU, 0x1B0CU, 0x1BFCU, 0x13FCU, 0x7BFCU, 0x73FEU, 0x03FCU, 0x1BFCU, 0x3F6CU, 0x7F6EU, 0x3264U, 0x0060U}, 1U},
  {0x6E90U, {0x00E0U, 0x7BF4U, 0x7F77U, 0x7FFEU, 0x7FFCU, 0x3FFCU, 0x3FFCU, 0x07FCU, 0x37FCU, 0x7FCCU, 0x67FCU, 0x1EFCU, 0x3E7EU, 0x7FFEU, 0x37FEU, 0x0000U}, 1U},
  {0x7247U, {0x0030U, 0x7030U, 0x7030U, 0x3830U, 0x1830U, 0x1FF0U, 0x1FF0U, 0x1FF0U, 0x1C00U, 0x1FFEU, 0x1FFEU, 0x1C60U, 0x1C60U, 0x1C60U, 0x1C70U, 0x0000U}, 1U},
  {0x7528U, {0x3018U, 0x709EU, 0x39DEU, 0x39CEU, 0x19CEU, 0x1FFEU, 0x1FFEU, 0x19CEU, 0x19CEU, 0x1FFEU, 0x1FFEU, 0x19CEU, 0x1FFEU, 0x1FFEU, 0x1FFCU, 0x0000U}, 1U},
  {0x76EEU, {0x1000U, 0x1818U, 0x1FF8U, 0x1FF8U, 0x1818U, 0x1FF8U, 0x1FF8U, 0x1818U, 0x1818U, 0x1FF8U, 0x1FF8U, 0x1818U, 0x1FF8U, 0x1FF8U, 0x1C78U, 0x0000U}, 1U},
  {0x79EFU, {0x1B00U, 0x1F87U, 0x1B8EU, 0x79CEU, 0xFAFCU, 0x7FD8U, 0x3FFCU, 0x3FFCU, 0x7FCCU, 0xFFCCU, 0x7FCCU, 0x79CCU, 0x7DFCU, 0x7FFCU, 0x0EFCU, 0x0000U}, 1U},
  {0x7B14U, {0x00F8U, 0x03FEU, 0x03FEU, 0x7F86U, 0x7FFEU, 0x03FEU, 0x7FF8U, 0x3FFCU, 0x3FF8U, 0x3FF8U, 0x66D8U, 0x7EF8U, 0x3FFEU, 0x1F7EU, 0x1C70U, 0x0830U}, 1U},
  {0x7B97U, {0x3030U, 0x7C30U, 0x1C30U, 0x7FFEU, 0x7FFEU, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x3FF8U, 0x7FD8U, 0x7FFEU, 0x3FFEU, 0x1C70U, 0x1860U}, 1U},
  {0x7CFBU, {0x0300U, 0x6784U, 0x778EU, 0x399EU, 0x1DB8U, 0x3D9CU, 0x3FFEU, 0x3FFCU, 0x1FB8U, 0x1FF0U, 0x1FF8U, 0x07B8U, 0x3F80U, 0x3FFCU, 0x01FCU, 0x0000U}, 1U},
  {0x7D27U, {0x4700U, 0x779CU, 0x7FFCU, 0x3DF8U, 0x3FFCU, 0x3FF8U, 0x3FF0U, 0x3FF0U, 0x6FFEU, 0x6FFFU, 0x6CF8U, 0x6DF8U, 0x6DDCU, 0x6FFCU, 0x2FFCU, 0x0000U}, 1U},
  {0x7EDFU, {0x020CU, 0x473EU, 0x7FBFU, 0x7FB6U, 0x01F0U, 0x7CF0U, 0x7EF4U, 0x3BFEU, 0x7BFEU, 0x7DDCU, 0x7EF8U, 0x7FFEU, 0x33FFU, 0x3870U, 0x3870U, 0x0020U}, 1U},
  {0x7F6EU, {0x0000U, 0xFFFFU, 0x7FFEU, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x1FF8U, 0x7FFEU, 0x3FFEU, 0x3FFEU, 0x376EU, 0x3FFEU, 0x3FFCU, 0x0000U}, 1U},
  {0x80FDU, {0x2600U, 0x7F7EU, 0x77FEU, 0x7FE6U, 0x7FF0U, 0x7FFEU, 0x7FFCU, 0x7FE0U, 0x7F7EU, 0x7FFEU, 0x7FE6U, 0x777CU, 0x3F7EU, 0x1E6CU, 0x1C60U, 0x0000U}, 1U},
  {0x81F3U, {0x0000U, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x19B8U, 0x3FF8U, 0x1FF8U, 0x1D8CU, 0x3FFCU, 0x1FF8U, 0x0F70U, 0x07A0U, 0x3FFCU, 0x7FFEU, 0x3FFCU, 0x0000U}, 1U},
  {0x8BA1U, {0x1030U, 0x3830U, 0x3C30U, 0x3E30U, 0x3E30U, 0x3E30U, 0x3830U, 0x3830U, 0xFBFFU, 0xFFFFU, 0x03FEU, 0x1830U, 0x1C30U, 0x3830U, 0x3830U, 0x1030U}, 1U},
  {0x8BBEU, {0x0602U, 0x3F9EU, 0x7FFFU, 0x3CF8U, 0x3CF0U, 0x3DF8U, 0x339CU, 0x37FCU, 0x77FCU, 0xFF1EU, 0x739EU, 0x1B98U, 0x1D98U, 0x39F8U, 0x31F8U, 0x0000U}, 1U},
  {0x8BD5U, {0x2006U, 0x740EU, 0x3FDFU, 0x3FFFU, 0x3FFAU, 0x33B8U, 0x33B0U, 0x37F0U, 0xF7F0U, 0xF070U, 0x07FEU, 0x3FFEU, 0x387CU, 0x707EU, 0x307CU, 0x0020U}, 1U},
  {0x8BF7U, {0x031CU, 0x331CU, 0x3B1CU, 0x3FFCU, 0x3FFCU, 0x37FCU, 0x33FCU, 0x33FCU, 0x77FFU, 0xF7FEU, 0x73FCU, 0x1BFEU, 0x3FFEU, 0x77FEU, 0x7060U, 0x0060U}, 1U},
  {0x8D25U, {0x4182U, 0xE3EFU, 0x73FFU, 0x3F7CU, 0x1E38U, 0x7B78U, 0x7B7CU, 0x7BECU, 0x7FECU, 0x7FCCU, 0x7FFFU, 0x6B7FU, 0x7F60U, 0x7F70U, 0x0070U, 0x0030U}, 1U},
  {0x8D77U, {0x0000U, 0xE7FEU, 0xFFFFU, 0x7C78U, 0x7CFEU, 0x7FEEU, 0x7FC6U, 0x3CC0U, 0x7FFCU, 0x7FFCU, 0x0C0CU, 0x7F0CU, 0x7FFCU, 0x0CFCU, 0x0C80U, 0x0C00U}, 1U},
  {0x8D8AU, {0x0000U, 0x47FEU, 0xEFFFU, 0x7E66U, 0x7DFEU, 0x7FFEU, 0x7FFCU, 0x3DFCU, 0x7FFCU, 0x7FFEU, 0x0DFCU, 0x7FFEU, 0x7FFEU, 0x0C3EU, 0x0C3CU, 0x0C20U}, 1U},
  {0x8F6CU, {0x0C18U, 0x1C3CU, 0x1C78U, 0x7CF8U, 0x7FDCU, 0x1EFEU, 0x7CFEU, 0x7EE0U, 0x7FFFU, 0x7DFEU, 0x3C60U, 0x7FFEU, 0x7FFEU, 0x3860U, 0x1C70U, 0x1800U}, 1U},
  {0x8F93U, {0x180CU, 0x1BEEU, 0x1BEEU, 0x7BFEU, 0xFFFEU, 0x1F7EU, 0x7BFEU, 0xFFFEU, 0x7FFEU, 0x7FC6U, 0x37FFU, 0x7FFEU, 0x7DF8U, 0x39F0U, 0x38E0U, 0x1040U}, 1U},
  {0x8FC7U, {0x0000U, 0xE7FEU, 0xFFFFU, 0x7C78U, 0x3878U, 0x3818U, 0x3998U, 0x39D8U, 0xFB98U, 0xFB18U, 0x0018U, 0x3FFEU, 0x3FFEU, 0x7018U, 0x7018U, 0x0018U}, 1U},
  {0x8FD4U, {0x40FEU, 0xEFFEU, 0x7FFFU, 0x3FCEU, 0x3FFEU, 0x3F78U, 0x3F78U, 0x3BF8U, 0x7BDCU, 0x73FCU, 0x13FCU, 0x3B00U, 0x3BFEU, 0x33FEU, 0x303CU, 0x0000U}, 1U},
  {0x8FDEU, {0x41FEU, 0xFFFFU, 0x7FFFU, 0x3860U, 0x3FFEU, 0x3FFEU, 0x3060U, 0x37FCU, 0x7FFEU, 0x7360U, 0x33F0U, 0x3FFEU, 0x3FFEU, 0x30E0U, 0x30E0U, 0x0000U}, 1U},
  {0x9009U, {0x0000U, 0x67FEU, 0xFFFFU, 0x3F3EU, 0x3FBEU, 0x3BB6U, 0x39B0U, 0x39F0U, 0xFFFEU, 0x7FFEU, 0x1660U, 0x3FFCU, 0x3BFCU, 0x3360U, 0x33E0U, 0x0060U}, 1U},
  {0x91C7U, {0x0180U, 0x6182U, 0xF98EU, 0x3D9FU, 0x1FBCU, 0x0FF0U, 0x7FFEU, 0x7FFEU, 0x19F0U, 0x1DB8U, 0x1BB8U, 0x3B9CU, 0x3FD0U, 0x3FFCU, 0x01FCU, 0x0000U}, 1U},
  {0x91CDU, {0x0000U, 0x7FFEU, 0x7FFEU, 0x3FFCU, 0x3FFCU, 0x1FFCU, 0x1FFCU, 0x1FFCU, 0x1FFCU, 0x1FF8U, 0x7FFEU, 0xFFFFU, 0x3D80U, 0x3FFCU, 0x3FF8U, 0x0000U}, 1U},
  {0x91CFU, {0x0000U, 0x7FFEU, 0x7FFEU, 0x3FFCU, 0x1FF8U, 0x3FFCU, 0x1FF8U, 0x3FFCU, 0x7FFEU, 0x7FFEU, 0x1FF8U, 0x1FFCU, 0x1FFCU, 0x1FFCU, 0x1FF8U, 0x0000U}, 1U},
  {0x9488U, {0x1810U, 0x1C38U, 0x1E38U, 0x1F38U, 0x1A38U, 0x7E38U, 0x7F38U, 0x1838U, 0x3FFFU, 0x7FFFU, 0xE038U, 0x7F38U, 0x3F38U, 0x3838U, 0x1C38U, 0x1000U}, 1U},
  {0x954DU, {0x1260U, 0x3766U, 0x3FFFU, 0x3FFCU, 0x3FFEU, 0x7FFEU, 0x7FFCU, 0x3BFEU, 0x3FFEU, 0x7FFEU, 0x63FEU, 0x7FFEU, 0x3FFEU, 0x39FCU, 0x3870U, 0x0000U}, 1U},
  {0x957FU, {0x0C00U, 0x1E06U, 0x1F1EU, 0x0FBEU, 0x0D78U, 0x0CE0U, 0x0CC0U, 0x7FFEU, 0xFFFEU, 0x0CC0U, 0x0DE0U, 0x0CF0U, 0x0C78U, 0x0C3CU, 0x0E1CU, 0x0000U}, 1U},
  {0x963BU, {0x6000U, 0x6FFEU, 0x6FFEU, 0x798CU, 0x7D8CU, 0x7DFCU, 0x6DFCU, 0x7D8CU, 0x799CU, 0x79FCU, 0x79FCU, 0x7D8CU, 0x7DFCU, 0x7FFCU, 0x7DF8U, 0x0000U}, 1U},
  {0x964DU, {0x6060U, 0x6060U, 0x6374U, 0x73FEU, 0x7FFCU, 0x7FFCU, 0x6FFCU, 0x7F76U, 0x7FFEU, 0x7BFEU, 0x7FF8U, 0x7FD8U, 0x7DFCU, 0x7DFCU, 0x7DC0U, 0x0080U}, 1U},
  {0x969CU, {0x6060U, 0x6060U, 0x67FEU, 0x7FFEU, 0x7FFCU, 0x7FFCU, 0x6FFCU, 0x7FFCU, 0x7BFCU, 0x7BFEU, 0x7FFEU, 0x7FF8U, 0x7FFEU, 0x7FFEU, 0x04E0U, 0x0060U}, 1U},
  {0x9700U, {0x1018U, 0x36FCU, 0x36DCU, 0x36CCU, 0x3FFCU, 0x3FFCU, 0x7FFEU, 0x7FFEU, 0x1FF8U, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x1FFCU, 0x3FFCU, 0x0000U}, 1U},
  {0x9879U, {0x0706U, 0x0F8FU, 0x03DEU, 0x41FCU, 0x7FFEU, 0x7FFEU, 0x3FFEU, 0x39FEU, 0x39BEU, 0x39FEU, 0x39FEU, 0x7970U, 0xFE70U, 0x7FFFU, 0x03FEU, 0x0000U}, 1U},
  {0xFF01U, {0x0000U, 0x0000U, 0x0380U, 0x0380U, 0x0100U, 0x0180U, 0x0180U, 0x0180U, 0x0380U, 0x0380U, 0x0380U, 0x0380U, 0x0380U, 0x0180U, 0x0000U, 0x0000U}, 1U},
  {0xFF0CU, {0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0380U, 0x0180U, 0x0380U, 0x0380U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0000U}, 1U},
  {0xFF1AU, {0x0000U, 0x0000U, 0x0000U, 0x0180U, 0x0180U, 0x0000U, 0x0000U, 0x0000U, 0x0000U, 0x0180U, 0x0180U, 0x0180U, 0x0000U, 0x0000U, 0x0000U, 0x0000U}, 1U},
  {0x8017U, {0x1C1CU, 0x1C3EU, 0xFC3FU, 0xFE37U, 0x7F30U, 0x3FF0U, 0x1FFEU, 0x7F7EU, 0x7FF0U, 0x7FFEU, 0x7F7EU, 0x7FF0U, 0x7FF0U, 0x7FFEU, 0x1C1CU, 0x0800U}, 1U},
  {0x5230U, {0x001CU, 0x781EU, 0x7FDEU, 0x0FC6U, 0x0C36U, 0x7FB6U, 0x3FB6U, 0x2C36U, 0x7FF6U, 0x7FF6U, 0x1BB6U, 0x1F36U, 0x7FF6U, 0x7FC6U, 0x0006U, 0x0000U}, 1U},
  {0x56F4U, {0x3004U, 0x7FFEU, 0x7FFEU, 0x738EU, 0x73FEU, 0x73FEU, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x7FFEU, 0x738EU, 0x7FFEU, 0x3FFCU, 0x0000U}, 1U},
  {0x8303U, {0x0000U, 0x61FEU, 0x73FEU, 0x3B86U, 0x1FB8U, 0x1FF8U, 0x7B9CU, 0x739CU, 0x7FFCU, 0x3FFCU, 0x3E60U, 0x7FFEU, 0xFFFEU, 0x7FFEU, 0x0660U, 0x0000U}, 1U},
  {0x534FU, {0x3400U, 0x3E70U, 0x3778U, 0x33B8U, 0x3398U, 0x3F9BU, 0x37DFU, 0x37DEU, 0x37DEU, 0xFCD8U, 0xFFF8U, 0x37FCU, 0x33F8U, 0x30C0U, 0x30C0U, 0x00C0U}, 1U},
  {0x6362U, {0x7202U, 0x7F8EU, 0x3FDEU, 0x39F8U, 0x78F0U, 0xFFFFU, 0x7FFEU, 0x3F6CU, 0x3B6CU, 0x7BFEU, 0xFFFCU, 0x3BB8U, 0x39F8U, 0x39FCU, 0x38E0U, 0x00C0U}, 1U},
  {0x66F4U, {0x700EU, 0x7EFEU, 0x7FFEU, 0x0F80U, 0x1F80U, 0x1FFCU, 0x3FFCU, 0x398CU, 0x3FFCU, 0x3FFCU, 0x3FFCU, 0x3FFCU, 0x3186U, 0x7FFFU, 0x7FFEU, 0x0000U}, 1U},
  {0x8BAEU, {0x1600U, 0x3F8EU, 0x3FDFU, 0x3DFEU, 0x3EF0U, 0x3EF0U, 0x39F8U, 0x39B8U, 0x7998U, 0xFBFCU, 0x536CU, 0x1B6CU, 0x1F6EU, 0x38EEU, 0x38C0U, 0x0040U}, 1U},
};

/* 解码字符串中的一个 UTF-8 字符并推进读取位置。 */
static uint8_t ST7789_ReadUtf8Codepoint(const char *str, uint16_t *index, uint32_t *codepoint)
{
  /* 字符串仅需支持界面使用的 UTF-8；无效序列替换为问号并跳过续字节。 */
  uint8_t first = (uint8_t)str[*index];

  if (first < 0x80U)
  {
    *codepoint = first;  // 中文说明：用于记录或传递codepoint相关数据的变量
    (*index)++;
    return 1U;
  }
  if ((first & 0xE0U) == 0xC0U && str[*index + 1U] != '\0' &&
      ((uint8_t)str[*index + 1U] & 0xC0U) == 0x80U)
  {
    *codepoint = ((uint32_t)(first & 0x1FU) << 6) |
                 ((uint32_t)((uint8_t)str[*index + 1U] & 0x3FU));
    *index += 2U;
    return 1U;
  }
  if ((first & 0xF0U) == 0xE0U && str[*index + 1U] != '\0' && str[*index + 2U] != '\0' &&
      ((uint8_t)str[*index + 1U] & 0xC0U) == 0x80U &&
      ((uint8_t)str[*index + 2U] & 0xC0U) == 0x80U)
  {
    *codepoint = ((uint32_t)(first & 0x0FU) << 12) |
                 ((uint32_t)((uint8_t)str[*index + 1U] & 0x3FU) << 6) |
                 ((uint32_t)((uint8_t)str[*index + 2U] & 0x3FU));
    *index += 3U;
    return 1U;
  }

  *codepoint = '?';  // 中文说明：用于记录或传递codepoint相关数据的变量
  (*index)++;
  while ((((uint8_t)str[*index]) & 0xC0U) == 0x80U)
  {
    (*index)++;
  }
  return 0U;
}

/* 按 Unicode 码点查找内置中文字模。 */
static const ST7789_CjkGlyph_t *ST7789_FindCjkGlyph(uint32_t codepoint)
{
  uint16_t i = 0U;  // 中文说明：循环计数器

  for (i = 0U; i < (uint16_t)(sizeof(g_cjk_font) / sizeof(g_cjk_font[0])); i++)
  {
    if (g_cjk_font[i].codepoint == codepoint)
    {
      return &g_cjk_font[i];
    }
  }

  return NULL;
}

/* 将帧命令中的一行 ASCII/中文文字栅格化到像素缓冲区。 */
static void ST7789_RenderTextRow(const ST7789_FrameCommand_t *command, uint16_t y,
                                uint16_t *row_pixels)
{
  uint16_t index = 0U;  // 中文说明：数组或缓冲区索引
  uint32_t cursor_x = command->x;  // 中文说明：用于记录或传递cursor x相关数据的变量
  const uint32_t relative_y = (uint32_t)y - command->y;
  const char *str = command->data.text.text;  // 中文说明：用于记录或传递str相关数据的变量
  const uint8_t scale = command->data.text.scale;  // 中文说明：用于记录或传递scale相关数据的变量
  const uint8_t ascii_width =
    (uint8_t)((ST7789_FONT_WIDTH * scale + 1U) / 2U);
  const uint8_t ascii_height =
    (uint8_t)((ST7789_FONT_HEIGHT * scale + 1U) / 2U);
  const uint8_t cjk_size = (uint8_t)(ST7789_CJK_WIDTH * scale / 4U);

  while (str[index] != '\0')
  {
    uint32_t codepoint = 0U;  // 中文说明：用于记录或传递codepoint相关数据的变量
    uint8_t is_valid = ST7789_ReadUtf8Codepoint(str, &index, &codepoint);

    if (codepoint < 0x80U)
    {
      uint8_t ch = (uint8_t)codepoint;
      if (ch < 32U || ch > 126U)
      {
        ch = '?';  // 中文说明：用于记录或传递ch相关数据的变量
      }

      if (relative_y < ascii_height)
      {
        uint8_t output_col = 0U;  // 中文说明：用于记录或传递output col相关数据的变量
        uint8_t source_row = (uint8_t)(relative_y * 2U / scale);

        for (output_col = 0U; output_col < ascii_width; output_col++)
        {
          uint8_t source_col = (uint8_t)(output_col * 2U / scale);
          uint8_t font_byte =
            g_font5x7[(ch - 32U) * ST7789_FONT_WIDTH + source_col];
          uint32_t pixel_x = cursor_x + output_col;  // 中文说明：用于记录或传递pixel x相关数据的变量
          if (pixel_x < ST7789_WIDTH)
          {
            row_pixels[pixel_x] =
              ((font_byte >> source_row) & 0x01U) != 0U ?
              command->data.text.fg_color : command->data.text.bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
          }
        }
      }

      cursor_x += ascii_width + 2U;
    }
    else
    {
      const ST7789_CjkGlyph_t *glyph = is_valid ? ST7789_FindCjkGlyph(codepoint) : NULL;

      if (relative_y < cjk_size)
      {
        if (glyph != NULL)
        {
          uint8_t col = 0U;  // 中文说明：用于记录或传递col相关数据的变量
          uint8_t glyph_row = (uint8_t)(relative_y * 4U / scale);
          if (glyph->reverse_rows != 0U)
          {
            glyph_row = (uint8_t)(ST7789_CJK_HEIGHT - 1U - glyph_row);
          }
          for (col = 0U; col < cjk_size; col++)
          {
            uint32_t pixel_x = cursor_x + col;  // 中文说明：用于记录或传递pixel x相关数据的变量
            if (pixel_x < ST7789_WIDTH)
            {
              uint8_t glyph_col = (uint8_t)(col * 4U / scale);
              row_pixels[pixel_x] =
                ((glyph->rows[glyph_row] &
                  (uint16_t)(0x8000U >> glyph_col)) != 0U) ?
                command->data.text.fg_color : command->data.text.bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
            }
          }
        }
        else if (cursor_x < ST7789_WIDTH)
        {
          uint8_t col = 0U;  // 中文说明：用于记录或传递col相关数据的变量
          if (relative_y < ascii_height)
          {
            uint8_t source_row = (uint8_t)(relative_y * 2U / scale);
            for (col = 0U; col < ascii_width; col++)
            {
              uint8_t source_col = (uint8_t)(col * 2U / scale);
              uint8_t font_byte =
                g_font5x7[('?' - 32) * ST7789_FONT_WIDTH + source_col];
              uint16_t color = ((font_byte >> source_row) & 0x01U) != 0U ?
                               command->data.text.fg_color : command->data.text.bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
              uint32_t pixel_x = cursor_x + col;  // 中文说明：用于记录或传递pixel x相关数据的变量
              if (pixel_x < ST7789_WIDTH)
              {
                row_pixels[pixel_x] = color;  // 中文说明：用于记录或传递row pixels相关数据的变量
              }
            }
          }
        }
      }

      cursor_x += cjk_size;  // 中文说明：用于记录或传递cjk size相关数据的变量
    }
  }
}

/* 开始缓存一帧绘图命令并设置整帧背景色。 */
void ST7789_BeginFrame(uint16_t background_color)
{
  if ((g_frame_active != 0U) || (g_frame_rendering != 0U))
  {
    Error_Handler();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  g_frame_active = 1U;  // 中文说明：LCD帧绘制是否正在进行
  g_frame_command_count = 0U;  // 中文说明：当前帧绘制命令数量
  g_frame_background_color = background_color;  // 中文说明：LCD帧背景色
}

/* 合成当前帧的绘图命令，并启动分批刷屏。 */
void ST7789_EndFrame(void)
{
  if (g_frame_active == 0U)
  {
    Error_Handler();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  g_frame_active = 0U;  // 中文说明：LCD帧绘制是否正在进行
  g_frame_rendering = 1U;  // 中文说明：LCD帧内容是否正在渲染
  g_frame_dma_pending = 0U;  // 中文说明：LCD帧DMA传输是否正在等待
  g_frame_setup_step = 0U;  // 中文说明：LCD帧初始化阶段
  g_frame_next_y = 0U;  // 中文说明：当前帧下一渲染行坐标
}

/* 每次仅提交一段 DMA，命令和像素均通过状态机异步发送。 */
void ST7789_Task(void)
{
  uint16_t rows_remaining = 0U;  // 中文说明：用于记录或传递rows remaining相关数据的变量

  if (g_frame_rendering == 0U)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_frame_dma_pending != 0U)
  {
    if (HAL_SPI_GetState(&hspi1) == HAL_SPI_STATE_BUSY_TX)
    {
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    if (hspi1.ErrorCode != HAL_SPI_ERROR_NONE)
    {
      Error_Handler();
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    g_frame_dma_pending = 0U;  // 中文说明：LCD帧DMA传输是否正在等待
    if (g_frame_next_y >= ST7789_HEIGHT)
    {
      HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_SET);
      g_frame_rendering = 0U;  // 中文说明：LCD帧内容是否正在渲染
      g_frame_command_count = 0U;  // 中文说明：当前帧绘制命令数量
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
  }

  if (g_frame_setup_step < 6U)
  {
    switch (g_frame_setup_step)
    {
      case 0U:
        g_frame_window_data[0] = 0U;  // 中文说明：LCD帧窗口参数缓冲区
        g_frame_window_data[1] = 0U;  // 中文说明：LCD帧窗口参数缓冲区
        g_frame_window_data[2] = (uint8_t)((ST7789_WIDTH - 1U) >> 8U);
        g_frame_window_data[3] = (uint8_t)(ST7789_WIDTH - 1U);
        HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_RESET);
        ST7789_StartFrameDma(&g_frame_column_command, 1U);
        break;
      case 1U:
        HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
        ST7789_StartFrameDma(g_frame_window_data, sizeof(g_frame_window_data));
        break;
      case 2U:
        HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_RESET);
        ST7789_StartFrameDma(&g_frame_row_command, 1U);
        break;
      case 3U:
        g_frame_window_data[0] = 0U;  // 中文说明：LCD帧窗口参数缓冲区
        g_frame_window_data[1] = 0U;  // 中文说明：LCD帧窗口参数缓冲区
        g_frame_window_data[2] = (uint8_t)((ST7789_HEIGHT - 1U) >> 8U);
        g_frame_window_data[3] = (uint8_t)(ST7789_HEIGHT - 1U);
        HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
        ST7789_StartFrameDma(g_frame_window_data, sizeof(g_frame_window_data));
        break;
      case 4U:
        HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_RESET);
        ST7789_StartFrameDma(&g_frame_memory_command, 1U);
        break;
      default:
        HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
        g_frame_setup_step = 6U;  // 中文说明：LCD帧初始化阶段
        break;
    }

    if (g_frame_setup_step < 5U)
    {
      g_frame_setup_step++;
      g_frame_dma_pending = 1U;  // 中文说明：LCD帧DMA传输是否正在等待
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
    if (g_frame_setup_step == 5U)
    {
      g_frame_setup_step++;
      g_frame_dma_pending = 1U;  // 中文说明：LCD帧DMA传输是否正在等待
      return;  // 中文说明：用于记录或传递return相关数据的变量
    }
  }

  rows_remaining = (uint16_t)(ST7789_HEIGHT - g_frame_next_y);
  if (rows_remaining > ST7789_FRAME_TASK_ROWS)
  {
    rows_remaining = ST7789_FRAME_TASK_ROWS;  // 中文说明：用于记录或传递rows remaining相关数据的变量
  }

  {
    uint16_t row_pixels[ST7789_WIDTH];  // 中文说明：用于记录或传递row pixels相关数据的变量
    uint16_t rows_to_send = (rows_remaining > ST7789_FRAME_TRANSFER_ROWS) ?
                            ST7789_FRAME_TRANSFER_ROWS : rows_remaining;  // 中文说明：用于记录或传递rows remaining相关数据的变量
    uint16_t row = 0U;  // 中文说明：用于记录或传递row相关数据的变量
    uint16_t command_index = 0U;  // 中文说明：数组或列表索引

    for (row = 0U; row < rows_to_send; row++)
    {
      uint16_t x = 0U;  // 中文说明：用于记录或传递x相关数据的变量
      uint16_t current_y = (uint16_t)(g_frame_next_y + row);
      for (x = 0U; x < ST7789_WIDTH; x++)
      {
        row_pixels[x] = g_frame_background_color;  // 中文说明：用于记录或传递row pixels相关数据的变量
      }

      for (command_index = 0U; command_index < g_frame_command_count; command_index++)
      {
        const ST7789_FrameCommand_t *command = &g_frame_commands[command_index];  // 中文说明：用于记录或传递command相关数据的变量
        if (command->type == ST7789_FRAME_COMMAND_RECT)
        {
          uint32_t rect_bottom = (uint32_t)command->y + command->data.rect.h;
          uint32_t rect_right = (uint32_t)command->x + command->data.rect.w;
          uint32_t x_end = (rect_right > ST7789_WIDTH) ? ST7789_WIDTH : rect_right;
          uint32_t fill_x = command->x;  // 中文说明：用于记录或传递fill x相关数据的变量
          if ((current_y >= command->y) && ((uint32_t)current_y < rect_bottom))
          {
            for (; fill_x < x_end; fill_x++)
            {
              row_pixels[fill_x] = command->data.rect.color;  // 中文说明：用于记录或传递row pixels相关数据的变量
            }
          }
        }
        else if ((command->type == ST7789_FRAME_COMMAND_TEXT) &&
                 (current_y >= command->y) &&
                 ((uint32_t)current_y < (uint32_t)command->y +
                     (ST7789_CJK_HEIGHT * command->data.text.scale / 4U)))
        {
          ST7789_RenderTextRow(command, current_y, row_pixels);
        }
        else if ((command->type == ST7789_FRAME_COMMAND_BITMAP48) &&
                 (current_y >= command->y) &&
                 ((uint32_t)current_y < (uint32_t)command->y + 48U))
        {
          uint8_t column = 0U;  // 中文说明：用于记录或传递column相关数据的变量
          uint8_t bitmap_row = (uint8_t)(current_y - command->y);
          for (column = 0U; column < 48U; column++)
          {
            uint16_t pixel_x = (uint16_t)(command->x + column);
            row_pixels[pixel_x] =
                ((command->data.bitmap48.rows[bitmap_row] &
                  (1ULL << (47U - column))) != 0ULL) ?
                command->data.bitmap48.fg_color :
                command->data.bitmap48.bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
          }
        }
      }

      for (x = 0U; x < ST7789_WIDTH; x++)
      {
        uint16_t buffer_index = (uint16_t)(row * ST7789_WIDTH * 2U + x * 2U);
        g_frame_transfer_buffer[buffer_index] = (uint8_t)(row_pixels[x] >> 8);
        g_frame_transfer_buffer[buffer_index + 1U] = (uint8_t)row_pixels[x];
      }
    }

    ST7789_StartFrameDma(g_frame_transfer_buffer,
                         (uint16_t)(rows_to_send * ST7789_WIDTH * 2U));
    g_frame_dma_pending = 1U;  // 中文说明：LCD帧DMA传输是否正在等待
    g_frame_next_y = (uint16_t)(g_frame_next_y + rows_to_send);
  }
}

/* 返回整帧是否仍在分批传输。 */
uint8_t ST7789_FrameIsBusy(void)
{
  return g_frame_rendering;
}

/* 将指定中文字模按 RGB565 像素写入显示区域。 */
static void ST7789_DrawCjkGlyph(uint16_t x, uint16_t y, const ST7789_CjkGlyph_t *glyph,
                                uint16_t fg_color, uint16_t bg_color)
{
  uint8_t row = 0U;  // 中文说明：用于记录或传递row相关数据的变量
  uint8_t col = 0U;  // 中文说明：用于记录或传递col相关数据的变量
  uint8_t row_data[ST7789_CJK_WIDTH * 2U];  // 中文说明：数据缓冲区或数据集合

  ST7789_SetWindow(x, y, x + ST7789_CJK_WIDTH - 1U, y + ST7789_CJK_HEIGHT - 1U);
  ST7789_WriteCommand(ST7789_RAMWR);
  HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_RESET);

  for (row = 0U; row < ST7789_CJK_HEIGHT; row++)
  {
    uint8_t glyph_row = (glyph->reverse_rows != 0U) ?
                        (uint8_t)(ST7789_CJK_HEIGHT - 1U - row) : row;
    for (col = 0U; col < ST7789_CJK_WIDTH; col++)
    {
      uint16_t color = ((glyph->rows[glyph_row] & (uint16_t)(0x8000U >> col)) != 0U) ? fg_color : bg_color;
      row_data[col * 2U] = (uint8_t)(color >> 8);
      row_data[col * 2U + 1U] = (uint8_t)color;
    }
    ST7789_TransmitDma(row_data, sizeof(row_data));
  }

  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_SET);
}

/* 按内置 5x7 字模绘制放大的单个 ASCII 字符。 */
static void ST7789_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fg_color, uint16_t bg_color)
{
  uint8_t col = 0;  // 中文说明：用于记录或传递col相关数据的变量
  uint8_t row = 0;  // 中文说明：用于记录或传递row相关数据的变量
  uint8_t byte = 0;  // 中文说明：用于记录或传递byte相关数据的变量
  uint8_t scale_x = 0;  // 中文说明：用于记录或传递scale x相关数据的变量
  uint8_t scale_y = 0;  // 中文说明：用于记录或传递scale y相关数据的变量
  uint8_t row_data[ST7789_FONT_WIDTH * ST7789_ASCII_SCALE * 2U];  // 中文说明：数据缓冲区或数据集合
  uint16_t index = ST7789_CHAR_INDEX(ch);

  if (ch < 32 || ch > 126)
  {
    ch = '?';  // 中文说明：用于记录或传递ch相关数据的变量
    index = ST7789_CHAR_INDEX(ch);
  }

  ST7789_SetWindow(x, y,
                   x + ST7789_FONT_WIDTH * ST7789_ASCII_SCALE - 1U,
                   y + ST7789_FONT_HEIGHT * ST7789_ASCII_SCALE - 1U);
  ST7789_WriteCommand(ST7789_RAMWR);
  HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_RESET);

  for (row = 0U; row < ST7789_FONT_HEIGHT; row++)
  {
    for (scale_y = 0U; scale_y < ST7789_ASCII_SCALE; scale_y++)
    {
      uint8_t pos = 0U;  // 中文说明：用于记录或传递pos相关数据的变量
      for (col = 0U; col < ST7789_FONT_WIDTH; col++)
      {
        byte = g_font5x7[index * ST7789_FONT_WIDTH + col];  // 中文说明：用于记录或传递byte相关数据的变量
        for (scale_x = 0U; scale_x < ST7789_ASCII_SCALE; scale_x++)
        {
          uint16_t color = ((byte >> row) & 0x01U) != 0U ? fg_color : bg_color;
          row_data[pos++] = (uint8_t)(color >> 8);
          row_data[pos++] = (uint8_t)color;
        }
      }
      ST7789_TransmitDma(row_data, sizeof(row_data));
    }
  }

  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_SET);
}

#define ST7789_MADCTL 0x36 // 中文说明：ST7789存储访问控制寄存器命令
#define ST7789_COLMOD 0x3A // 中文说明：ST7789像素格式设置命令
#define ST7789_DISPON 0x29 // 中文说明：ST7789打开显示命令
#define ST7789_SLPOUT 0x11 // 中文说明：ST7789退出睡眠命令
#define ST7789_SWRESET 0x01 // 中文说明：ST7789软件复位命令
#define ST7789_INVON 0x21 // 中文说明：ST7789开启反色显示命令
#define ST7789_NORON 0x13 // 中文说明：ST7789正常显示模式命令

#define ST7789_RGB565(r, g, b) ((uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | ((b & 0xF8) >> 3))) // 中文说明：将RGB888分量转换为RGB565颜色值

/* 设置命令/数据模式并通过 SPI 阻塞发送数据。 */
static void ST7789_Send(uint8_t *data, uint16_t len, uint8_t is_data)
{
  HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, is_data ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(&hspi1, data, len, 100);
  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_SET);
}

/* 执行 ST7789 硬件复位并等待芯片稳定。 */
void ST7789_Reset(void)
{
  HAL_GPIO_WritePin(TFT_RES_GPIO_Port, TFT_RES_Pin, GPIO_PIN_RESET);
  HAL_Delay(20);
  HAL_GPIO_WritePin(TFT_RES_GPIO_Port, TFT_RES_Pin, GPIO_PIN_SET);
  HAL_Delay(120);
}

/* 向 ST7789 发送一条控制命令。 */
void ST7789_WriteCommand(uint8_t cmd)
{
  ST7789_Send(&cmd, 1, 0);
}

/* 向 ST7789 发送一个参数数据字节。 */
void ST7789_WriteData(uint8_t data)
{
  ST7789_Send(&data, 1, 1);
}

/* 设置后续像素写入使用的显示窗口坐标。 */
void ST7789_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
  uint8_t data[4];  // 中文说明：数据缓冲区

  data[0] = (x0 >> 8) & 0xFF;
  data[1] = x0 & 0xFF;  // 中文说明：待发送、接收或解析的数据缓冲区
  data[2] = (x1 >> 8) & 0xFF;
  data[3] = x1 & 0xFF;  // 中文说明：待发送、接收或解析的数据缓冲区

  ST7789_WriteCommand(ST7789_CASET);
  ST7789_WriteData(data[0]);
  ST7789_WriteData(data[1]);
  ST7789_WriteData(data[2]);
  ST7789_WriteData(data[3]);

  data[0] = (y0 >> 8) & 0xFF;
  data[1] = y0 & 0xFF;  // 中文说明：待发送、接收或解析的数据缓冲区
  data[2] = (y1 >> 8) & 0xFF;
  data[3] = y1 & 0xFF;  // 中文说明：待发送、接收或解析的数据缓冲区

  ST7789_WriteCommand(ST7789_RASET);
  ST7789_WriteData(data[0]);
  ST7789_WriteData(data[1]);
  ST7789_WriteData(data[2]);
  ST7789_WriteData(data[3]);
}

/* 以指定 RGB565 颜色填充矩形或缓存矩形绘图命令。 */
void ST7789_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
  static uint8_t pixel_buffer[512U];  // 中文说明：用于记录或传递pixel buffer相关数据的变量
  uint32_t bytes_remaining = (uint32_t)w * (uint32_t)h * 2U;
  uint16_t chunk_size = 0U;  // 中文说明：用于记录或传递chunk size相关数据的变量
  uint16_t i = 0U;  // 中文说明：循环计数器

  if (w == 0 || h == 0)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_frame_active != 0U)
  {
    ST7789_AppendRectCommand(x, y, w, h, color);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  for (i = 0U; i < sizeof(pixel_buffer); i += 2U)
  {
    pixel_buffer[i] = (uint8_t)(color >> 8);
    pixel_buffer[i + 1U] = (uint8_t)color;
  }

  ST7789_SetWindow(x, y, x + w - 1, y + h - 1);
  ST7789_WriteCommand(ST7789_RAMWR);

  HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_RESET);

  while (bytes_remaining > 0U)
  {
    chunk_size = (bytes_remaining > sizeof(pixel_buffer)) ?
                 (uint16_t)sizeof(pixel_buffer) : (uint16_t)bytes_remaining;
    ST7789_TransmitDma(pixel_buffer, chunk_size);
    bytes_remaining -= chunk_size;  // 中文说明：用于记录或传递chunk size相关数据的变量
  }

  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_SET);
}

/* 校验并解码 RLE 调色板图像到显示屏指定区域。 */
uint8_t ST7789_DrawRleImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                            const uint8_t *rle, uint32_t rle_size,
                            const uint16_t *palette, uint8_t palette_size,
                            uint8_t palette_index_bits)
{
  uint8_t row_data[ST7789_WIDTH * 2U];  // 中文说明：数据缓冲区或数据集合
  uint32_t total_pixels = (uint32_t)w * (uint32_t)h;
  uint32_t decoded_pixels = 0U;  // 中文说明：用于记录或传递decoded pixels相关数据的变量
  uint32_t offset = 0U;  // 中文说明：缓冲区偏移量
  uint16_t column = 0U;  // 中文说明：用于记录或传递column相关数据的变量
  uint8_t palette_index_mask = 0U;  // 中文说明：状态或使能位掩码

  if ((w == 0U) || (h == 0U) || (x >= ST7789_WIDTH) || (y >= ST7789_HEIGHT) ||
      (w > (ST7789_WIDTH - x)) || (h > (ST7789_HEIGHT - y)) ||
      (rle == NULL) || (rle_size == 0U) || (palette == NULL) ||
      (palette_size == 0U) || (palette_index_bits == 0U) ||
      (palette_index_bits > 4U) ||
      (palette_size > (uint8_t)(1U << palette_index_bits)))
  {
    return 0U;
  }

  /* 先完整验证 RLE 长度和调色板索引，避免错误数据导致只画出半张图。 */
  palette_index_mask = (uint8_t)((1U << palette_index_bits) - 1U);
  while (offset < rle_size)
  {
    uint8_t token = rle[offset++];  // 中文说明：用于记录或传递token相关数据的变量
    uint32_t run_length = (uint32_t)(token >> palette_index_bits) + 1U;
    uint8_t palette_index = token & palette_index_mask;  // 中文说明：数组或列表索引

    if ((palette_index >= palette_size) || (run_length > (total_pixels - decoded_pixels)))
    {
      return 0U;
    }
    decoded_pixels += run_length;  // 中文说明：压缩像素连续长度
  }

  if (decoded_pixels != total_pixels)
  {
    return 0U;
  }

  ST7789_SetWindow(x, y, x + w - 1U, y + h - 1U);
  ST7789_WriteCommand(ST7789_RAMWR);
  HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_RESET);

  for (offset = 0U; offset < rle_size; offset++)
  {
    uint8_t token = rle[offset];  // 中文说明：用于记录或传递token相关数据的变量
    uint32_t run_length = (uint32_t)(token >> palette_index_bits) + 1U;
    uint16_t color = palette[token & palette_index_mask];  // 中文说明：用于记录或传递color相关数据的变量

    while (run_length > 0U)
    {
      row_data[column * 2U] = (uint8_t)(color >> 8);
      row_data[(column * 2U) + 1U] = (uint8_t)color;
      column++;
      run_length--;

      if (column == w)
      {
        ST7789_TransmitDma(row_data, (uint16_t)(w * 2U));
        column = 0U;  // 中文说明：用于记录或传递column相关数据的变量
      }
    }
  }

  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_SET);
  return 1U;
}

/* 绘制指定半径和颜色的实心圆角矩形。 */
void ST7789_FillRoundRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t radius, uint16_t color)
{
  uint16_t row = 0U;  // 中文说明：用于记录或传递row相关数据的变量

  if (w == 0U || h == 0U)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  if (radius > w / 2U)
  {
    radius = w / 2U;  // 中文说明：用于记录或传递radius相关数据的变量
  }
  if (radius > h / 2U)
  {
    radius = h / 2U;  // 中文说明：用于记录或传递radius相关数据的变量
  }

  if (h > 2U * radius)
  {
    ST7789_FillRect(x, y + radius, w, h - 2U * radius, color);
  }

  for (row = 0U; row < radius; row++)
  {
    uint16_t inset = 0U;  // 中文说明：用于记录或传递inset相关数据的变量
    uint32_t dy = (uint32_t)(radius - row);
    uint16_t dx = 0U;  // 中文说明：用于记录或传递dx相关数据的变量

    while (dx < radius &&
           ((uint32_t)(dx + 1U) * (dx + 1U) + dy * dy) <= (uint32_t)radius * radius)
    {
      dx++;
    }
    inset = (uint16_t)(radius - dx);

    ST7789_FillRect(x + inset, y + row, w - 2U * inset, 1U, color);
    ST7789_FillRect(x + inset, y + h - 1U - row, w - 2U * inset, 1U, color);
  }
}

/* 使用指定颜色填满整个显示屏。 */
void ST7789_FillScreen(uint16_t color)
{
  ST7789_FillRect(0, 0, ST7789_WIDTH, ST7789_HEIGHT, color);
}

/* 在指定坐标绘制一个 RGB565 像素。 */
void ST7789_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
  ST7789_FillRect(x, y, 1, 1, color);
}

/* 绘制支持 UTF-8 中文和 ASCII 的普通字号字符串。 */
void ST7789_DrawString(uint16_t x, uint16_t y, const char *str, uint16_t fg_color, uint16_t bg_color)
{
  uint16_t cursor_x = x;  // 中文说明：用于记录或传递cursor x相关数据的变量
  uint16_t i = 0U;  // 中文说明：循环计数器

  if (str == NULL)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_frame_active != 0U)
  {
    ST7789_AppendTextCommand(x, y, str, fg_color, bg_color,
                             ST7789_ASCII_SCALE * 2U);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  while (str[i] != '\0')
  {
    uint32_t codepoint = 0U;  // 中文说明：用于记录或传递codepoint相关数据的变量
    uint8_t is_valid = ST7789_ReadUtf8Codepoint(str, &i, &codepoint);
    if (codepoint < 0x80U)
    {
      ST7789_DrawChar(cursor_x, y, (char)codepoint, fg_color, bg_color);
      cursor_x += ST7789_ASCII_ADVANCE;  // 中文说明：用于记录或传递ST7789 ASCII ADVANCE相关数据的变量
    }
    else
    {
      const ST7789_CjkGlyph_t *glyph = is_valid ? ST7789_FindCjkGlyph(codepoint) : NULL;
      if (glyph != NULL)
      {
        ST7789_DrawCjkGlyph(cursor_x, y, glyph, fg_color, bg_color);
      }
      else
      {
        ST7789_DrawChar(cursor_x, y, '?', fg_color, bg_color);
      }
      cursor_x += ST7789_CJK_WIDTH;  // 中文说明：用于记录或传递ST7789 CJK WIDTH相关数据的变量
    }
  }
}

/* 在帧缓存模式下添加大字号字符串绘制命令。 */
void ST7789_DrawStringLarge(uint16_t x, uint16_t y, const char *str,
                            uint16_t fg_color, uint16_t bg_color)
{
  if (str == NULL)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  if (g_frame_active == 0U)
  {
    Error_Handler();
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }
  ST7789_AppendTextCommand(x, y, str, fg_color, bg_color, 5U);
}

/* 绘制按行编码的 48x48 单色位图。 */
void ST7789_DrawBitmap48(uint16_t x, uint16_t y, const uint64_t *rows,
                         uint16_t fg_color, uint16_t bg_color)
{
  uint8_t row_data[48U * 2U];  // 中文说明：数据缓冲区或数据集合
  uint16_t row = 0U;  // 中文说明：用于记录或传递row相关数据的变量

  if ((rows == NULL) ||
      (x > ST7789_WIDTH - 48U) || (y > ST7789_HEIGHT - 48U))
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  if (g_frame_active != 0U)
  {
    ST7789_AppendBitmap48Command(x, y, rows, fg_color, bg_color);
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  ST7789_SetWindow(x, y, x + 47U, y + 47U);
  ST7789_WriteCommand(ST7789_RAMWR);
  HAL_GPIO_WritePin(TFT_DC_GPIO_Port, TFT_DC_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_RESET);

  for (row = 0U; row < 48U; row++)
  {
    uint8_t column = 0U;  // 中文说明：用于记录或传递column相关数据的变量
    uint16_t offset = 0U;  // 中文说明：缓冲区偏移量

    for (column = 0U; column < 48U; column++)
    {
      uint16_t color = (rows[row] & (1ULL << (47U - column))) != 0ULL ?
                       fg_color : bg_color;  // 中文说明：用于记录或传递bg color相关数据的变量
      row_data[offset++] = (uint8_t)(color >> 8);
      row_data[offset++] = (uint8_t)color;
    }
    ST7789_TransmitDma(row_data, sizeof(row_data));
  }

  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_SET);
}

/* 计算普通字号 UTF-8 字符串在屏幕上的显示宽度。 */
uint16_t ST7789_GetStringWidth(const char *str)
{
  uint16_t width = 0U;  // 中文说明：用于记录或传递width相关数据的变量
  uint16_t i = 0U;  // 中文说明：循环计数器

  if (str == NULL)
  {
    return 0U;
  }

  while (str[i] != '\0')
  {
    uint32_t codepoint = 0U;  // 中文说明：用于记录或传递codepoint相关数据的变量
    uint8_t is_valid = ST7789_ReadUtf8Codepoint(str, &i, &codepoint);
    if (codepoint < 0x80U)
    {
      width += ST7789_ASCII_ADVANCE;  // 中文说明：用于记录或传递ST7789 ASCII ADVANCE相关数据的变量
    }
    else
    {
      width += ST7789_CJK_WIDTH;  // 中文说明：用于记录或传递ST7789 CJK WIDTH相关数据的变量
      (void)is_valid;
    }
  }

  return width;
}

/* 计算大字号 UTF-8 字符串在屏幕上的显示宽度。 */
uint16_t ST7789_GetLargeStringWidth(const char *str)
{
  uint16_t width = 0U;  // 中文说明：用于记录或传递width相关数据的变量
  uint16_t i = 0U;  // 中文说明：循环计数器

  if (str == NULL)
  {
    return 0U;
  }

  while (str[i] != '\0')
  {
    uint32_t codepoint = 0U;  // 中文说明：用于记录或传递codepoint相关数据的变量
    (void)ST7789_ReadUtf8Codepoint(str, &i, &codepoint);
    width += (codepoint < 0x80U) ?
             (uint16_t)((ST7789_FONT_WIDTH * 5U + 1U) / 2U + 2U) :
             (uint16_t)(ST7789_CJK_WIDTH * 5U / 4U);
  }
  return width;
}

/* 在给定宽度的区域内水平居中绘制字符串。 */
void ST7789_DrawCenteredString(uint16_t x, uint16_t y, uint16_t box_w, const char *str, uint16_t fg_color, uint16_t bg_color)
{
  uint16_t width = 0U;  // 中文说明：用于记录或传递width相关数据的变量
  uint16_t start_x = x;  // 中文说明：用于记录或传递start x相关数据的变量

  if (str == NULL)
  {
    return;  // 中文说明：用于记录或传递return相关数据的变量
  }

  width = ST7789_GetStringWidth(str);
  if (box_w > width)
  {
    start_x = x + (box_w - width) / 2U;
  }

  ST7789_DrawString(start_x, y, str, fg_color, bg_color);
}

/* 将有符号整数转换为文本并绘制到屏幕。 */
void ST7789_DrawNumber(uint16_t x, uint16_t y, int32_t value, uint16_t fg_color, uint16_t bg_color)
{
  char text[16];  // 中文说明：用于记录或传递text相关数据的变量
  snprintf(text, sizeof(text), "%ld", (long)value);
  ST7789_DrawString(x, y, text, fg_color, bg_color);
}

/*
 * 复位并配置 ST7789 显示方向、色彩格式和显示状态。
 * 此处不再同步填充整屏；应用启动后由 BootSplash_Show() 提交首个
 * 完整帧，避免初始化阶段为发送整屏黑色像素而等待多轮 DMA 结束。
 */
void ST7789_Init(void)
{
  /* 复位后退出睡眠、设置方向和 RGB565 格式，再打开显示。 */
  ST7789_Reset();

  ST7789_WriteCommand(ST7789_SWRESET);
  HAL_Delay(150);

  ST7789_WriteCommand(ST7789_SLPOUT);
  HAL_Delay(120);

  ST7789_WriteCommand(ST7789_MADCTL);
  ST7789_WriteData(0x60);

  ST7789_WriteCommand(ST7789_COLMOD);
  ST7789_WriteData(0x55);

  ST7789_WriteCommand(ST7789_INVON);
  ST7789_WriteCommand(ST7789_NORON);
  ST7789_WriteCommand(ST7789_DISPON);
}
