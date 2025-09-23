#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <math.h>

#define TFT_CS   10
#define TFT_DC   9
#define TFT_RST  8
#define ENC_CW   2    // A相（割り込み）
#define ENC_CCW  3    // B相（読むだけ）
#define ENC_Z  4    // Z相（原点）
#define Volume   A0   // 信号強度(0..VOLTAGE_RESOLUTION)

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);

// ========= 画面レイアウト =========
struct Point{ int16_t x; int16_t y; };
const Point CIRCLE_CENTER = {125, 120};   // {x座標, y座標}
const uint8_t CIRCLE_R = 80;
const uint8_t OUTSIDE_IN = 20;     //外周の内側 
const uint8_t OUTSIDE_OUT = 40;    //外周の外側
const uint8_t INSIDE_IN = 18;      //内周の内側
const uint8_t INSIDE_OUT = 32;      //内周の外側
const int ANGLE_OFFSET_DEG = 90;    //pixelを描画する位置を90° オフセット
const int ANGLE_DIR =+1;    //+1=そのまま  /-1=回転方向を反転(CW/CCWが逆なら-1)

const uint16_t BG = ILI9341_BLACK;
const uint8_t  TEXT_SIZE = 3;
const Point    TEXT_POS  = {240, 120};    // {x座標, y座標}

const int DEAD_BAND = 3;                 // %の最小変化量
const uint16_t UPDATE_MS = 40;
const uint16_t VOLTAGE_RESOLUTION = 719; // 信号強度分解能

// ========= エンコーダ設定 =========
// ENC_RESOLUTION は「A相(またはB相)のパルス数/1回転」を想定
// ×4逓倍で使うので COUNTS_PER_REV = ENC_RESOLUTION * 4
const int ENC_RESOLUTION = 50;                 // エンコーダー分解能
const long COUNTS_PER_REV = (long)ENC_RESOLUTION * 4;
volatile long zeroCounts = 0;   //zでｾﾞﾛ合わせする為の基準カウント

// ========= 共有状態 =========
volatile long enc_pos = 0;        // ×4逓倍カウント
volatile uint8_t lastAB = 0;      // A/Bの前回2bit

int lastShown = -1;
unsigned long lastUpdate = 0;
int16_t lastBx=0, lastBy=0; uint16_t lastBw=0, lastBh=0;

// 角度ステップの重複描画を避ける（1度単位）
int lastPlottedDeg = -1;

// 角度ごとの前半半径(px)を記憶。未描画は-1
int16_t prevRadius[360];
volatile bool clearRequested = false;   //画面再描画するときに使用

int lastDegDrawn = -1;    //直前にプロットした角度
unsigned long lastDrawMs = 0;   //直前描画時刻
long lastPosRaw = 0;    //直前スナップショットの生カウント

const int CONNECT_MAX_DEG = 6;   //これ以上離れたら角度は結ばない
const uint16_t CONNECT_MAX_MS = 25;   //前回描画から最大許容時間

static inline int angDeltaDeg(int a, int b){
  int d = (b - a + 540) % 360 - 180;
  return d;
}


// ========= ユーティリティ =========
uint16_t text_color(uint16_t pct){
  if      (pct >= 80) return ILI9341_BLUE;
  else if (pct >= 60) return ILI9341_GREEN;
  else                return ILI9341_RED;
}

void draw_Value(Point pos, uint16_t fg, uint16_t bg, uint8_t tsize, int value, const char* suffix){
  char buf[16];
  if (suffix) snprintf(buf, sizeof(buf), "%d%s", value, suffix);
  else        snprintf(buf, sizeof(buf), "%d", value);

  if (lastBw && lastBh) tft.fillRect(lastBx, lastBy, lastBw, lastBh, bg);

  int16_t bx, by; uint16_t bw, bh;
  tft.setTextSize(tsize);
  tft.getTextBounds(buf, pos.x, pos.y, &bx, &by, &bw, &bh);
  tft.setCursor(pos.x, pos.y);
  tft.setTextColor(fg);
  tft.print(buf);
  lastBx = bx; lastBy = by; lastBw = bw; lastBh = bh;
}

void draw_circle(Point cpos, uint8_t r, uint16_t color){ tft.drawCircle(cpos.x, cpos.y, r, color); }

void drawDashedCircle(Point cpos, uint8_t r, uint16_t color, int dashLen, int gapLen){
  const int steps = 360;
  for (int i = 0; i < steps; i++){
    if (i % (dashLen + gapLen) < dashLen){
      float th = (2.0f * M_PI * i) / steps;
      int16_t x = cpos.x + (int16_t)roundf(r * cosf(th));
      int16_t y = cpos.y + (int16_t)roundf(r * sinf(th));
      tft.drawPixel(x, y, color);
    }
  }
}

// 極座標点プロット（角度deg, 半径r, 色c）
void plotPolarPoint(int deg, float r, uint16_t c){
  float th = deg * (M_PI / 180.0f);
  int16_t x = CIRCLE_CENTER.x + (int16_t)roundf(r * cosf(th));
  int16_t y = CIRCLE_CENTER.y + (int16_t)roundf(r * sinf(th));
  //tft.drawPixel(x, y, c);      // 見やすく小さな点を打つ
  tft.fillCircle(x, y, 1, c);   // 太らせたいなら 
}

void drawPolarGrid(){
  tft.fillScreen(BG);
  // 100%の円
  draw_circle(CIRCLE_CENTER, CIRCLE_R, ILI9341_WHITE);
  // 80%: 破線（内外）
  //drawDashedCircle(CIRCLE_CENTER, CIRCLE_R + OUTSIDE_IN, ILI9341_DARKGREY, 10, 5);
  drawDashedCircle(CIRCLE_CENTER, CIRCLE_R - INSIDE_IN, ILI9341_DARKGREY, 15, 5);
  // 60%: 破線（内外）
  //drawDashedCircle(CIRCLE_CENTER, CIRCLE_R + OUTSIDE_OUT, ILI9341_DARKGREY, 2, 5);
  drawDashedCircle(CIRCLE_CENTER, CIRCLE_R - INSIDE_OUT, ILI9341_DARKGREY, 3, 5);
  drawHeadMarker();
}

// 角度(deg)・半径(r)　→　画面座標
static inline void polarToXY(int deg, float r, int16_t& x, int16_t& y){
  float th = (float)deg * (float)M_PI / 180.0f;
  x = CIRCLE_CENTER.x + (int16_t)lroundf(r * cosf(th));
  y = CIRCLE_CENTER.y + (int16_t)lroundf(r * sinf(th));
}

// 背景を"再現"しながら線を消す(Bresenhamで1pxずつ復元)
void eraseLineRestoreBG(int16_t x0, int16_t y0, int16_t x1, int16_t y1){
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  while (true){
    uint16_t c = bgColorReproduction(x0, y0);
    tft.drawPixel(x0, y0, c);
    if (x0 == x1 && y0 == y1) break;
    int e2 = err << 1;
    if (e2 >= dy){ err += dy; x0 += sx; }
    if (e2 <= dx){ err += dx; y0 += sy; }
  }
}

// 色付きで線を描く(細線)
static inline void drawLineColored(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t col){
  tft.drawLine(x0, y0, x1, y1, col);
}

// ========= 割り込み（Aのエッジだけ） =========
// Aのエッジごとに A/B を同時読みして遷移判定（×4逓倍）
static inline void ISR_AB(){
  // 超短いグリッチ抑制（必要に応じて調整）
  static uint32_t last_us = 0;
  uint32_t now = micros();
  if (now - last_us < 15) { last_us = now; return; } // 15us未満は無視
  last_us = now;

  uint8_t a = (uint8_t)digitalRead(ENC_CW);
  uint8_t b = (uint8_t)digitalRead(ENC_CCW);
  uint8_t ab = (a << 1) | b;

  uint8_t key = (lastAB << 2) | ab;
  switch (key){
    // 正回転 (+1)
    case 0b0001: case 0b0111: case 0b1110: case 0b1000: enc_pos++; break;
    // 逆回転 (-1)
    case 0b0010: case 0b1011: case 0b1101: case 0b0100: enc_pos--; break;
    default: break; // 不正遷移は無視
  }
  lastAB = ab;
}

// Zパルスで画面クリア（任意）
void ISR_Z(){
  zeroCounts = enc_pos;    //現在値を0にする
  clearRequested = true;    //画面のリフレッシュ要求
  lastPlottedDeg = -1;
}

// 再描画：元の背景
uint16_t bgColorReproduction(int16_t x, int16_t y){
  if(x < 0 || x >= tft.width() || y < 0 || y >= tft.height()) return BG;   //画面外ならBG
  
  // 幾何計算(中心からの距離＆角度)
  float dx = (float)x - (float)CIRCLE_CENTER.x;
  float dy = (float)y - (float)CIRCLE_CENTER.y;
  float dist = sqrtf(dx*dx + dy*dy);    //平方根

  // 角度インデックス(破線パターンと揃える)
  const int steps = 360;
  float theta = atan2f(dy, dx);                 // -π...+π
  if(theta < 0) theta += 2.0f * (float)M_PI;    //0...2π
  int i = (int)lroundf(theta * (steps / (2.0f * (float)M_PI)));
  if(i >= steps) i -= steps;

  // 近似許容(何px以内なら同じ円とみなすか)
  const float tol = 0.7f;

  auto onDashed = [&](int dashLen, int gapLen)->bool {
    int period = dashLen + gapLen;
    return (i % period) < dashLen;
  };

  // 100%の実線
  if(fabsf(dist - (float)CIRCLE_R) <= tol) return ILI9341_WHITE;

  // +10の破線
  if(fabsf(dist - (float)(CIRCLE_R + OUTSIDE_IN)) <= tol){
    return onDashed(10, 5)? ILI9341_DARKGREY : BG;
  }
  // -10%の破線
  if(fabsf(dist - (float)(CIRCLE_R - INSIDE_IN)) <= tol){
    return onDashed(15, 5)? ILI9341_DARKGREY : BG;
  }
  // +20%の破線
  if (fabsf(dist - (float)(CIRCLE_R + OUTSIDE_OUT)) <= tol){
    return onDashed(3, 5)? ILI9341_DARKGREY : BG;
  }
  // どの線上でもなければ純粋な背景
  return BG;
}

//角度degの旧データを消して → 新しい半径r_newで点を打ち、さらに左右の隣(deg -1, deg +1)との線分を消して書き直す
void plotPolarPointReplaceLink(int deg, float r_new, uint16_t color){
  int dL = (deg + 359) % 360;   //左(deg-1)
  int dR = (deg + 1) % 360;   //右(deg+1)
  
  int16_t r_prev = prevRadius[deg];

  // 1)旧点の消去(背景復元)
  if (r_prev >= 0){
    int16_t x_prev, y_prev;
    polarToXY(deg, (float)r_prev, x_prev, y_prev);
    uint16_t bgpx = bgColorReproduction(x_prev, y_prev);
    tft.drawPixel(x_prev, y_prev, bgpx);
  }
  // 2)旧線分の消去(左右それぞれ、旧deg点と"隣の現行点”を結んだ線を消す)
  if(r_prev >= 0 && prevRadius[dL] >= 0){
    int16_t x0, y0, x1, y1;
    polarToXY(deg, (float)r_prev, x0, y0);
    polarToXY(dL, (float)prevRadius[dL], x1, y1);
    eraseLineRestoreBG(x0, y0, x1, y1);
  }
  if (r_prev >= 0 && prevRadius[dR] >= 0){
    int16_t x0, y0, x1, y1;
    polarToXY(deg, (float)r_prev, x0, y0);
    polarToXY(dR, (float)prevRadius[dR], x1, y1);
    eraseLineRestoreBG(x0, y0, x1, y1);
  }
  // 3)新しい点を描画
  int16_t x_new, y_new;
  polarToXY(deg, r_new, x_new, y_new);
  // tft.drawPixel(x_new, y_new, color);
  tft.fillCircle(x_new, y_new, 1, color);    // 太くしたければ

  // 4) 記録更新
  prevRadius[deg] = (int16_t)lroundf(r_new);

  // 5)新線分の描画(左右の隣と結ぶ)
  if (prevRadius[dL] >= 0){
    int16_t x0, y0, x1, y1;
    polarToXY(deg, r_new, x0, y0);
    polarToXY(dL, (float)prevRadius[dL], x1, y1);
    drawLineColored(x0, y0, x1, y1, color);
  }
  if (prevRadius[dR] >= 0){
    int16_t x0, y0, x1, y1;
    polarToXY(deg, r_new, x0, y0);
    polarToXY(dR, (float)prevRadius[dR], x1, y1);
    drawLineColored(x0, y0, x1, y1, color);
  }
}

// // 角度deg(0..359)に対して、前回の点を消してから新しい半径rで再描画
// void plotPolarPointReplace(int deg, float r_new, uint16_t color){
//   int16_t r_prev = prevRadius[deg];
//   if(r_prev >= 0){
//     float th = (float)deg * (float)M_PI / 180.0f;
//     int16_t x_prev = CIRCLE_CENTER.x + (int16_t)lroundf((float)r_prev * cosf(th));
//     int16_t y_prev = CIRCLE_CENTER.y + (int16_t)lroundf((float)r_prev * sinf(th));
//     uint16_t bgpx = bgColorReproduction(x_prev, y_prev);  
//     tft.drawPixel(x_prev, y_prev, bgpx);  //元のグリッド色で復元
//   }

//   // 新しい点を描く
//   float th = (float)deg * (float)M_PI / 180.0f;
//   int16_t x = CIRCLE_CENTER.x + (int16_t)lroundf(r_new * cosf(th));
//   int16_t y = CIRCLE_CENTER.y + (int16_t)lroundf(r_new * sinf(th));
//   tft.drawPixel(x, y, color);

//   // 記録(半径は整数pxでok)
//   prevRadius[deg] = (int16_t)lroundf(r_new);
// }

void drawHeadMarker(){
  int16_t x = CIRCLE_CENTER.x;
  int16_t y = CIRCLE_CENTER.y + CIRCLE_R;
  tft.fillTriangle(x-6, y+8, x+6, y+8, x, y+2, ILI9341_YELLOW);
}



void setup() {
  Serial.begin(115200);
  pinMode(Volume, INPUT);
  pinMode(ENC_CW, INPUT);
  pinMode(ENC_CCW, INPUT);
  pinMode(ENC_Z, INPUT);

  tft.begin();
  tft.setRotation(1);
  drawPolarGrid();

  // 初期AB状態取得 → 割り込み開始
  uint8_t a0 = (uint8_t)digitalRead(ENC_CW);
  uint8_t b0 = (uint8_t)digitalRead(ENC_CCW);
  lastAB = (a0 << 1) | b0;

  attachInterrupt(digitalPinToInterrupt(ENC_CW), ISR_AB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_CCW), ISR_AB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_Z), ISR_Z, RISING); // Zでクリア（好みで）

  for(int i = 0; i < 360; ++i) prevRadius[i] = -1;    //-1は未描画
}



void loop() {
  // 信号強度を平滑 → %化
  int vol = analogRead(Volume);
  static float volf = vol;
  volf += 0.2f * (vol - volf);
  int vols = (int)(volf + 0.5f);
  uint16_t pct = (uint16_t)(vols * 100 / VOLTAGE_RESOLUTION);

  if (clearRequested){
    clearRequested = false;
    drawPolarGrid();
    for (int i = 0; i < 360; ++i){    //記憶リセット
      prevRadius[i] = -1;
    }
    lastDegDrawn = -1;    //直前点リセット
    lastPlottedDeg = -1;
  }
  //if (pct > 100) pct = 100; // 念のためクリップ

  // %のテキスト表示（負荷低減のためデッドバンド＋間引き）
  unsigned long now = millis();
  if ((lastShown < 0) ||
      (abs((int)pct - lastShown) >= DEAD_BAND && (now - lastUpdate) >= UPDATE_MS)) {
    draw_Value(TEXT_POS, text_color(pct), BG, TEXT_SIZE, pct, "%");
    lastShown = pct;
    lastUpdate = now;
  }

  // 角度スナップショット（原子的に読む）
  noInterrupts();
  long pos = enc_pos;
  long zc = zeroCounts;   //z基準
  interrupts();

  long rel = pos - zc;    //zcを基準とした相対位置

  // 0..COUNTS_PER_REV-1に正規化
  long mod = rel % COUNTS_PER_REV;
  if (mod < 0) mod += COUNTS_PER_REV;

  // 機械角(0..359)
  int deg_mech = (int)((mod * 360L) / COUNTS_PER_REV);

  // 画面での見せ方：下=0°に回転、必要なら方向反転
  int deg_vis = ANGLE_OFFSET_DEG + ANGLE_DIR * deg_mech;
  deg_vis %= 360;
  if (deg_vis < 0) deg_vis += 360;

  // 角度が進んだときだけ点を打つ（過描画抑制）
  if (deg_vis != lastPlottedDeg){
    float r = (float)CIRCLE_R * (float)pct / 100.0f; // 半径（%→px）
    uint16_t col = text_color(pct);
    plotPolarPointReplaceLink(deg_vis, r, col);
    bool newStroke = false;
    int ddeg = 999;   //角度差
    if (lastDegDrawn >= 0) ddeg = abs(angDeltaDeg(lastDegDrawn, deg_vis));

    // 時間差
    unsigned long nowMs = millis();
    unsigned long dt = nowMs - lastDrawMs;

    // 回転方向：生カウントの増減で判定(ANGLE_DIRも考慮)
    long dpos = (enc_pos - lastPosRaw) * ANGLE_DIR;

    // "新しい筆"と判定する条件
    if (lastDegDrawn < 0)               newStroke = true;     // 初回
    else if (ddeg > CONNECT_MAX_DEG)    newStroke = true;     // 角度飛び
    else if (dt > CONNECT_MAX_MS)       newStroke = true;     // 時間空きすぎ
    else if (dpos == 0)                 newStroke = true;     // 動いていない
    else if ((dpos > 0) != (angDeltaDeg(lastDegDrawn, deg_vis) > 0))
                                        newStroke = true;     // 方向不一致(逆回転/折り返し)

    if (!newStroke && prevRadius[lastDegDrawn] >= 0){
      int16_t x0, y0, x1, y1;
      polarToXY(lastDegDrawn, (float)prevRadius[lastDegDrawn], x0, y0);
      polarToXY(deg_vis, r, x1, y1);
      drawLineColored(x0, y0, x1, y1, col);
    }

    // 直前情報の更新(毎回)
    lastPlottedDeg = deg_vis;
    lastDegDrawn = deg_vis;
    lastDrawMs = nowMs;
    lastPosRaw = enc_pos;
  }

  delay(0);
}
