#ifndef MAZE_H
#define MAZE_H

// --- DIMENSI LABIRIN ---
// Menentukan ukuran labirin. Kode ini saat ini diatur untuk labirin 4x4.
#define MAZE_N 4
#define CELLS (MAZE_N * MAZE_N)  // Jumlah total sel dalam labirin


// --- KONSTANTA ARAH ---
// Menentukan konstanta numerik untuk empat arah mata angin.
#define NORTH 0  // Utara
#define EAST 1   // Timur
#define SOUTH 2  // Selatan
#define WEST 3   // Barat

// --- ALAMAT PENYIMPANAN EEPROM ---
// Menentukan di mana dalam memori EEPROM data peta labirin akan disimpan.
#define EEPROM_MAGIC_ADDR 0                                        // Alamat untuk menyimpan nomor ajaib untuk memeriksa keberadaan data
#define EEPROM_MAGIC1 0x42                                         // Bagian pertama dari nomor ajaib
#define EEPROM_MAGIC2 0x24                                         // Bagian kedua dari nomor ajaib
#define EEPROM_WALL_KNOWN_ADDR 2                                   // Alamat awal untuk menyimpan flag pengetahuan dinding
#define EEPROM_WALL_PRESENT_ADDR (EEPROM_WALL_KNOWN_ADDR + CELLS)  // Alamat awal untuk menyimpan flag keberadaan dinding
#define BIT_DIR(d) (1 << (d))

// --- ARRAY DATA LABIRIN ---
// Array-array ini menyimpan informasi tentang labirin yang dipelajari selama eksplorasi.
uint8_t wallKnown[CELLS];    // Untuk setiap sel, bit-bit menunjukkan apakah dinding diketahui di arah N, E, S, W (1 = diketahui, 0 = tidak diketahui)
uint8_t wallPresent[CELLS];  // Untuk setiap sel, bit-bit menunjukkan apakah dinding ada di arah N, E, S, W (1 = ada dinding, 0 = tidak ada dinding)
uint8_t floodValue[CELLS];   // Untuk setiap sel, menyimpan nilai jarak yang dihitung oleh algoritma flood fill
bool visited[CELLS];         // Untuk setiap sel, menunjukkan apakah sel tersebut telah dikunjungi (true = dikunjungi, false = belum dikunjungi)



// --- POSISI START DAN TUJUAN ---
// Menentukan posisi awal dan sel-sel tujuan.
int startX = 0, startY = 0;  // Koordinat awal (0,0) adalah kiri-atas dalam logika kode ini
int curX = 0, curY = 0;      // Koordinat X dan Y saat ini dari robot
int curDir = NORTH;          // Arah awal yang menghadap robot
int targetCells[4];          // Array untuk menyimpan indeks linear dari sel-sel tujuan (misalnya, 4 sel tengah dalam labirin 16x16)

// --- VEKTOR ARAH ---
// Array untuk menghitung koordinat baru saat bergerak ke arah tertentu.
const int dx[4] = { 0, 1, 0, -1 };  // Perubahan X untuk UTARA, TIMUR, SELATAN, BARAT
const int dy[4] = { 1, 0, -1, 0 };  // Perubahan Y untuk UTARA, TIMUR, SELATAN, BARAT (Y meningkat ke Utara)


// --- PEMERIKSAAN NOMOR AJAIB EEPROM ---
// Digunakan untuk memverifikasi apakah data labirin yang valid ada di EEPROM saat startup.
#define EEPROM_MAGIC_ADDR 0
#define EEPROM_MAGIC1 0x42
#define EEPROM_MAGIC2 0x24


// Fungsi utilitas untuk konversi koordinat dan indeks sel
inline bool inBounds(int x, int y);            // Memeriksa apakah koordinat berada dalam labirin
inline int linearize(int x, int y);            // Mengonversi koordinat 2D ke indeks 1D
inline void idxToXY(int idx, int &x, int &y);  // Mengonversi indeks 1D ke koordinat 2D

// Fungsi untuk mengelola pengetahuan dinding
void setWallKnown(int x, int y, int dir, bool present);  // Mencatat pengetahuan dinding
bool isWallKnownAt(int x, int y, int dir);               // Memeriksa apakah pengetahuan dinding ada untuk arah tertentu
bool isWallPresentAt(int x, int y, int dir);

// Algoritma Flood Fill
void computeFlood();  // Menghitung jarak dari tujuan menggunakan BFS

// Perencanaan Jalur
int selectNextDirection();         // Memilih sel berikutnya untuk bergerak berdasarkan nilai flood
void SensorUpdateWalls();          // Mendeteksi dinding dan memperbarui peta internal
void clearMap();                   // Mengatur ulang semua data peta
void printCellInfo(int x, int y);  // Mencetak detail dari sel tertentu (untuk debugging)
void printAllCells();              // Mencetak detail dari semua sel (untuk debugging)
void saveMapToEEPROM();
bool loadMapFromEEPROM();




// --- FUNGSI UTILITAS ---
// Check Kondisi posisi x, y  index apakah masih dalam boundary atau batas
inline bool inBounds(int x, int y) {
  return x >= 0 && x < MAZE_N && y >= 0 && y < MAZE_N;
}
inline int linearize(int x, int y) {
  return y * MAZE_N + x;  // Konversi (x,y) 2D ke indeks 1D
}
inline void idxToXY(int idx, int &x, int &y) {
  x = idx % MAZE_N;  // Dapatkan koordinat x dari indeks
  y = idx / MAZE_N;  // Dapatkan koordinat y dari indeks
}

// Tandai dinding sebagai diketahui (dan potensial ada/tidak ada) di peta internal
// Juga perbarui pengetahuan sel tetangga.
void setWallKnown(int x, int y, int dir, bool present) {
  if (!inBounds(x, y)) return;  // Abaikan jika koordinat di luar batas
  int idx = linearize(x, y);    // Dapatkan indeks(x,y) 1D untuk sel
  // Tandai arah sebagai diketahui di array wallKnown
  wallKnown[idx] |= BIT_DIR(dir);
  if (present) {
    // Jika dinding ada, tandai di array wallPresent
    wallPresent[idx] |= BIT_DIR(dir);
  } else {
    // Jika tidak ada dinding, hapus bit di array wallPresent
    wallPresent[idx] &= ~BIT_DIR(dir);
  }

  // Perbarui pengetahuan sel tetangga juga
  int nx = x + dx[dir];            // Koordinat X tetangga
  int ny = y + dy[dir];            // Koordinat Y tetangga
  int opp = (dir + 2) % 4;         // Arah berlawanan (misalnya, UTARA -> SELATAN)
  if (inBounds(nx, ny)) {          // Periksa apakah tetangga ada
    int nidx = linearize(nx, ny);  // Dapatkan indeks 1D tetangga
    // Tandai arah berlawanan sebagai diketahui untuk tetangga
    wallKnown[nidx] |= BIT_DIR(opp);
    if (present) {
      // Tandai dinding berlawanan sebagai ada untuk tetangga
      wallPresent[nidx] |= BIT_DIR(opp);
    } else {
      // Tandai dinding berlawanan sebagai tidak ada untuk tetangga
      wallPresent[nidx] &= ~BIT_DIR(opp);
    }
  }
}

// Periksa apakah pengetahuan dinding ada untuk arah tertentu di sebuah sel
bool isWallKnownAt(int x, int y, int dir) {
  if (!inBounds(x, y)) return true;             // Perlakukan luar batas sebagai dinding yang diketahui
  int idx = linearize(x, y);                    // Dapatkan indeks 1D untuk sel
  return (wallKnown[idx] & BIT_DIR(dir)) != 0;  // Periksa apakah bit 'diketahui' disetel
}

// Periksa apakah dinding ada di arah tertentu di sebuah sel
bool isWallPresentAt(int x, int y, int dir) {
  if (!inBounds(x, y)) return true;               // Perlakukan luar batas sebagai dinding yang ada
  int idx = linearize(x, y);                      // Dapatkan indeks 1D untuk sel
  return (wallPresent[idx] & BIT_DIR(dir)) != 0;  // Periksa apakah bit 'ada' disetel
}

// --- FUNGSI EEPROM ---
// Menyimpan dan memuat peta labirin yang dipelajari ke/dari EEPROM
void saveMapToEEPROM() {
  // Simpan nomor ajaib untuk verifikasi integritas data
  EEPROM.update(EEPROM_MAGIC_ADDR, EEPROM_MAGIC1);
  EEPROM.update(EEPROM_MAGIC_ADDR + 1, EEPROM_MAGIC2);
  // Simpan flag pengetahuan dinding
  int base = EEPROM_WALL_KNOWN_ADDR;
  for (int i = 0; i < CELLS; ++i) {
    EEPROM.update(base + i, wallKnown[i]);
  }
  // Simpan flag keberadaan dinding
  base = EEPROM_WALL_PRESENT_ADDR;
  for (int i = 0; i < CELLS; ++i) {
    EEPROM.update(base + i, wallPresent[i]);
  }
  Serial.println("Peta disimpan ke EEPROM.");
}

bool loadMapFromEEPROM() {
  // Periksa nomor ajaib
  byte a = EEPROM.read(EEPROM_MAGIC_ADDR);
  byte b = EEPROM.read(EEPROM_MAGIC_ADDR + 1);
  if (a != EEPROM_MAGIC1 || b != EEPROM_MAGIC2) {
    Serial.println("Tidak ada peta valid di EEPROM.");
    return false;  // Tidak ditemukan peta valid
  }
  // Muat flag pengetahuan dinding
  int base = EEPROM_WALL_KNOWN_ADDR;
  for (int i = 0; i < CELLS; ++i) wallKnown[i] = EEPROM.read(base + i);
  // Muat flag keberadaan dinding
  base = EEPROM_WALL_PRESENT_ADDR;
  for (int i = 0; i < CELLS; ++i) wallPresent[i] = EEPROM.read(base + i);
  Serial.println("Peta dimuat dari EEPROM.");
  return true;  // Berhasil dimuat
}

// --- FUNGSI PETA DAN ALGORITMA ---
// Perbarui peta internal dengan informasi dinding yang terdeteksi di sel saat ini
void SensorUpdateWalls() {
  readWall();  // Dapatkan pembacaan sensor saat ini

  // Tentukan apakah dinding ada berdasarkan ambang batas sensor
  bool left_wall = sensorValue[0] < 700;   // Nilai sensor kiri di bawah ambang berarti dinding terdeteksi
  bool front_wall = sensorValue[1] < 100;  // Nilai sensor depan di bawah ambang berarti dinding terdeteksi
  bool right_wall = sensorValue[2] < 700;  // Nilai sensor kanan di bawah ambang berarti dinding terdeteksi

  // Tentukan arah labirin yang sesuai dengan arah menghadap robot saat ini
  int frontDir = curDir;            // Sensor depan sesuai dengan arah saat ini
  int leftDir = (curDir + 3) % 4;   // Sensor kiri sesuai dengan arah saat ini - 90 derajat
  int rightDir = (curDir + 1) % 4;  // Sensor kanan sesuai dengan arah saat ini + 90 derajat

  // Perbarui indikator LED berdasarkan deteksi dinding
  int stateL = left_wall ? HIGH : LOW;
  int stateR = right_wall ? HIGH : LOW;
  int stateF = front_wall ? HIGH : LOW;
  digitalWrite(YELLOW_LED, stateL);
  digitalWrite(RED_LED, stateR);
  digitalWrite(GREEN_LED, stateF);

  Serial.print("dinding depan : ");
  Serial.print(front_wall);
  Serial.print(" dinding kiri : ");
  Serial.print(left_wall);
  Serial.print(" dinding kanan : ");
  Serial.println(right_wall);

  // Catat dinding yang terdeteksi di peta internal untuk sel saat ini
  setWallKnown(curX, curY, frontDir, front_wall);
  setWallKnown(curX, curY, leftDir, left_wall);
  setWallKnown(curX, curY, rightDir, right_wall);

  // // Opsional: Sejajarkan jika terlalu dekat dengan dinding depan setelah bergerak
  // if (front_wall) {
  //   alignFront();
  // }
}

// Algoritma Flood Fill menggunakan Pencarian Luas Terbaik (BFS)
// Menghitung jarak terpendek dari setiap sel ke sel tujuan.
void computeFlood() {
  // Inisialisasi semua nilai flood ke angka tinggi (belum dikunjungi)
  for (int i = 0; i < CELLS; ++i) floodValue[i] = 255;

  // Gunakan antrian sirkular untuk BFS
  static int q[CELLS];  // Antrian untuk menyimpan indeks sel
  int head = 0, tail = 0;

  // Tambahkan semua sel tujuan ke antrian dengan jarak 0
  for (int t = 0; t < 4; ++t) {
    int idx = targetCells[t];
    if (idx >= 0 && idx < CELLS && floodValue[idx] != 0) {  // Periksa apakah sel tujuan valid
      floodValue[idx] = 0;                                  // Jarak ke tujuan adalah 0
      q[tail++] = idx;                                      // Tambahkan sel tujuan ke antrian
    }
  }

  // Proses antrian sampai kosong
  while (head != tail) {
    int idx = q[head++];          // Dapatkan sel berikutnya dari antrian
    if (head == CELLS) head = 0;  // Gulung jika perlu
    int x, y;
    idxToXY(idx, x, y);  // Dapatkan koordinat sel

    uint8_t base = floodValue[idx];  // Jarak sel saat ini

    // Periksa keempat arah dari sel saat ini
    for (int d = 0; d < 4; ++d) {
      // Lewati jika diketahui ada dinding di arah ini
      if (isWallKnownAt(x, y, d) && isWallPresentAt(x, y, d)) continue;

      int nx = x + dx[d];               // Koordinat X tetangga
      int ny = y + dy[d];               // Koordinat Y tetangga
      if (!inBounds(nx, ny)) continue;  // Lewati jika tetangga di luar batas

      int nidx = linearize(nx, ny);  // Dapatkan indeks 1D tetangga

      // Jika jarak tetangga bisa ditingkatkan (ditemukan jalur yang lebih pendek)
      if (floodValue[nidx] > base + 1) {
        floodValue[nidx] = base + 1;  // Perbarui jarak tetangga
        q[tail++] = nidx;             // Tambahkan tetangga ke antrian untuk memproses tetangganya nanti
        if (tail == CELLS) tail = 0;  // Gulung jika perlu
      }
    }
  }
}

int selectNextDirection() {
  int curIdx = linearize(curX, curY);     // Indeks sel saat ini
  uint8_t curFlood = floodValue[curIdx];  // Nilai flood sel saat ini

  // Temukan tetangga dengan nilai flood terendah yang dapat diakses
  int bestDir = -1;     // Arah ke sel terbaik yang ditemukan sejauh ini
  int bestFlood = 255;  // Nilai flood dari sel terbaik yang ditemukan sejauh ini

  for (int r = 0; r < 4; ++r) {
    int d = r;                                                                     // Arah (N, E, S, W)
    int nx = curX + dx[d], ny = curY + dy[d];                                      // Koordinat tetangga
    if (!inBounds(nx, ny)) continue;                                               // Lewati jika di luar batas
    if (isWallKnownAt(curX, curY, d) && isWallPresentAt(curX, curY, d)) continue;  // Lewati jika dinding terhalang

    int nidx = linearize(nx, ny);  // Indeks tetangga
    // Periksa apakah tetangga ini memiliki nilai flood yang lebih rendah (jalur yang lebih baik menuju tujuan)
    if (floodValue[nidx] < bestFlood) {
      bestFlood = floodValue[nidx];
      bestDir = d;
    }
  }

  // Jika ditemukan arah yang lebih baik menuju tujuan, kembalikan
  if (bestDir != -1 && bestFlood < curFlood) return bestDir;

  // Jika tidak ada jalur yang lebih baik diketahui, coba temukan tetangga yang belum dikunjungi (eksplorasi)
  int bestDirUnvisited = -1;
  for (int d = 0; d < 4; ++d) {
    int nx = curX + dx[d], ny = curY + dy[d];
    if (!inBounds(nx, ny)) continue;
    if (isWallKnownAt(curX, curY, d) && isWallPresentAt(curX, curY, d)) continue;  // Lewati jika dinding terhalang
    int nidx = linearize(nx, ny);
    // Lebih suka sel yang belum dikunjungi yang tidak lebih buruk dari posisi saat ini
    if (!visited[nidx] && floodValue[nidx] <= curFlood) {
      bestDirUnvisited = d;  // Menemukan tetangga yang belum dikunjungi untuk dieksplorasi
    }
  }
  if (bestDirUnvisited != -1) return bestDirUnvisited;

  // Jika tidak ditemukan gerakan valid (terjebak), kembalikan -1
  return bestDir;  // Ini akan menjadi -1 jika tidak ditemukan jalur
}

// --- FUNGSI DEBUGGING ---
// Atur ulang semua data peta (untuk pengujian)
void clearMap() {
  for (int i = 0; i < CELLS; ++i) {
    wallKnown[i] = 0;
    wallPresent[i] = 0;
    floodValue[i] = 255;
    visited[i] = false;
  }
}

// Cetak informasi untuk sel tertentu (untuk debugging)
void printCellInfo(int x, int y) {
  int idx = linearize(x, y);
  Serial.print("Sel ");
  Serial.print(x);
  Serial.print(",");
  Serial.print(y);
  Serial.print(" idx:");
  Serial.print(idx);
  Serial.print(" diketahui:");
  Serial.print(wallKnown[idx], BIN);  // Cetak dalam format biner
  Serial.print(" ada:");
  Serial.print(wallPresent[idx], BIN);
  Serial.print(" flood:");
  Serial.print(floodValue[idx]);
  Serial.print(" dikunjungi:");
  Serial.println(visited[idx] ? 1 : 0);
}

// Cetak informasi untuk semua sel (untuk debugging)
void printAllCells() {
  Serial.println("=== Status Peta ===");
  for (int y = MAZE_N - 1; y >= 0; --y) {  // Cetak dari baris atas ke bawah
    for (int x = 0; x < MAZE_N; ++x) {
      printCellInfo(x, y);
    }
  }
  Serial.println("==================");
}



#endif