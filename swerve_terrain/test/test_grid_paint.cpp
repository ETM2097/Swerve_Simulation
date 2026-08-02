// Copyright 2026 ETM2097
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Tests del nucleo puro de pintado OccupancyGrid -> Costmap2D.
// Consagran la semantica que el plugin de Nav2 (Task 7) asume:
//   - occ < 0 (desconocido en el grid): no toca el master.
//   - master == 255 (NO_INFORMATION): se sobreescribe cuando el terreno
//     SI sabe algo (occ > 0).
//   - En el resto, max(actual, occ*254/100) gana; occ >= 99 -> 254.
// Task 14 añade el marcado de libre observado (`free_max_occ`), desactivado
// por defecto (-1) para no alterar nada de lo anterior.

#include <gtest/gtest.h>
#include <cmath>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include "swerve_terrain/grid_paint.hpp"

using swerve_terrain::paintMaxFromGrid;
using swerve_terrain::Transform2D;

static nav_msgs::msg::OccupancyGrid makeGrid()
{
  nav_msgs::msg::OccupancyGrid g;
  g.info.resolution = 0.1;
  g.info.width = 10;
  g.info.height = 10;
  g.info.origin.position.x = 0.0;
  g.info.origin.position.y = 0.0;
  g.data.assign(100, 0);
  return g;
}

TEST(GridPaint, IdentityLethalAndGraded)
{
  auto g = makeGrid();
  g.data[5 * 10 + 5] = 100;   // celda (5,5) letal
  g.data[2 * 10 + 2] = 50;    // celda (2,2) coste medio
  nav2_costmap_2d::Costmap2D master(10, 10, 0.1, 0.0, 0.0, 0);
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10);
  EXPECT_EQ(master.getCost(5, 5), 254);
  EXPECT_EQ(master.getCost(2, 2), static_cast<unsigned char>(50 * 254 / 100));
  EXPECT_EQ(master.getCost(0, 0), 0);
}

TEST(GridPaint, UnknownDoesNotTouchAndMaxWins)
{
  auto g = makeGrid();
  g.data.assign(100, -1);
  g.data[3 * 10 + 3] = 10;
  nav2_costmap_2d::Costmap2D master(10, 10, 0.1, 0.0, 0.0, 0);
  master.setCost(7, 7, 100);
  master.setCost(3, 3, 200);
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10);
  EXPECT_EQ(master.getCost(7, 7), 100);    // desconocido: intacto
  EXPECT_EQ(master.getCost(3, 3), 200);    // max gana sobre 25
}

TEST(GridPaint, Translation)
{
  auto g = makeGrid();
  g.data[0] = 100;                          // celda grid (0,0): mundo grid (0.05,0.05)
  nav2_costmap_2d::Costmap2D master(10, 10, 0.1, 0.0, 0.0, 0);
  Transform2D tf; tf.x = 0.5; tf.y = 0.0;   // grid desplazado +0.5 en x del costmap
  paintMaxFromGrid(g, tf, master, 0, 0, 10, 10);
  EXPECT_EQ(master.getCost(5, 0), 254);     // mundo costmap (0.55,0.05)
  EXPECT_EQ(master.getCost(0, 0), 0);
}

// --- Task 14: marcado de "libre observado" (free_max_occ) -------------------
// Master inicializado a NO_INFORMATION (255), que es como arranca un costmap
// global sin capa estatica: sin esto se quedaria entero en desconocido.

static nav2_costmap_2d::Costmap2D makeUnknownMaster()
{
  return nav2_costmap_2d::Costmap2D(10, 10, 0.1, 0.0, 0.0, 255);
}

// (a) Desactivado (por defecto): semantica actual intacta, occ 0 no limpia.
TEST(GridPaintFreeMark, DisabledKeepsUnknown)
{
  auto g = makeGrid();                      // todo a occ 0 (libre observado)
  auto master = makeUnknownMaster();
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10);
  EXPECT_EQ(master.getCost(5, 5), 255);
  EXPECT_EQ(master.getCost(0, 0), 255);
}

// (b) Activado: master en NO_INFORMATION y occ 0 -> FREE_SPACE.
TEST(GridPaintFreeMark, ClearsUnknownToFree)
{
  auto g = makeGrid();
  auto master = makeUnknownMaster();
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 0);
  EXPECT_EQ(master.getCost(5, 5), 0);
  EXPECT_EQ(master.getCost(0, 0), 0);
}

// (c) Activado pero el master ya tiene coste: no se rebaja nunca.
TEST(GridPaintFreeMark, NeverLowersPaintedCost)
{
  auto g = makeGrid();
  auto master = makeUnknownMaster();
  master.setCost(3, 3, 200);                // coste ya pintado por otra capa
  master.setCost(4, 4, 254);                // letal
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 0);
  EXPECT_EQ(master.getCost(3, 3), 200);
  EXPECT_EQ(master.getCost(4, 4), 254);
  EXPECT_EQ(master.getCost(5, 5), 0);       // el resto si se limpia
}

// (d) occ por encima del umbral: sigue sin limpiarse (pinta su coste graduado).
TEST(GridPaintFreeMark, OccAboveThresholdIsNotFreed)
{
  auto g = makeGrid();
  g.data.assign(100, 50);                   // coste medio en todas
  auto master = makeUnknownMaster();
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 0);
  EXPECT_EQ(master.getCost(5, 5), static_cast<unsigned char>(50 * 254 / 100));
}

// (e) El umbral es un umbral: occ <= free_max_occ cuenta como libre.
TEST(GridPaintFreeMark, ThresholdMarksLowOccAsFree)
{
  auto g = makeGrid();
  g.data.assign(100, 5);
  auto master = makeUnknownMaster();
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 10);
  EXPECT_EQ(master.getCost(5, 5), 0);
}

// (f) Desconocido en el GRID (occ < 0) no es libre: nunca limpia, aunque el
// umbral este activo (occ -1 <= free_max_occ 0 seria cierto numericamente).
TEST(GridPaintFreeMark, GridUnknownIsNotFree)
{
  auto g = makeGrid();
  g.data.assign(100, -1);
  auto master = makeUnknownMaster();
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 0);
  EXPECT_EQ(master.getCost(5, 5), 255);
}

// --- Tarea D2 / Step 1: cota superior de free_max_occ ----------------------
// La condicion `occ <= free_max_occ` no tenia cota superior: con free_max_occ
// 100 (errata plausible de quien lee "ocupacion 0..100") TODA celda letal
// sobre master desconocido salia FREE_SPACE, en silencio. El nucleo debe
// mantener el invariante "una celda que pinta letal nunca sale libre" sea cual
// sea el umbral; el rechazo del valor absurdo lo hace la capa, que si puede
// registrar el error.

// (g) occ 100 (letal) con el umbral en el maximo de la escala: sigue letal.
TEST(GridPaintFreeMark, LethalIsNeverFreedByHighThreshold)
{
  auto g = makeGrid();
  g.data.assign(100, 100);                  // todo letal
  auto master = makeUnknownMaster();
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 100);
  EXPECT_EQ(master.getCost(5, 5), 254);
  EXPECT_EQ(master.getCost(0, 0), 254);
}

// (h) occ 99 es el primer valor que pinta 254: tampoco se libera con 99.
TEST(GridPaintFreeMark, Occ99IsNeverFreedByHighThreshold)
{
  auto g = makeGrid();
  g.data.assign(100, 99);
  auto master = makeUnknownMaster();
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 99);
  EXPECT_EQ(master.getCost(5, 5), 254);
}

// (i) La cota esta exactamente en 99: occ 98 con umbral 98 si es libre. Fija
// el borde para que nadie lo mueva sin verlo.
TEST(GridPaintFreeMark, Occ98BelowLethalStillFreed)
{
  auto g = makeGrid();
  g.data.assign(100, 98);
  auto master = makeUnknownMaster();
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 98);
  EXPECT_EQ(master.getCost(5, 5), 0);
}

// --- Tarea D2 / Step 3: huecos de test de la revision de la Task 14 --------

// (j) free_max_occ con transformada NO identidad (el test Translation de la
// Task 6 solo ejercita traslacion y sin umbral). Grid rotado 90 deg y
// trasladado: cubre exactamente el master, asi que todo debe quedar libre
// salvo la unica celda letal, que ha de aterrizar en su sitio.
TEST(GridPaintFreeMark, FreeMarkWithRotationAndTranslation)
{
  auto g = makeGrid();                      // [0,1]x[0,1] en el frame del grid
  g.data[0] = 100;                          // celda (0,0): centro (0.05,0.05)
  nav2_costmap_2d::Costmap2D master(10, 10, 0.1, 0.0, 0.0, 255);
  Transform2D tf; tf.x = 1.0; tf.y = 0.0; tf.yaw = M_PI / 2.0;
  // mundo = t + R*g  ->  wx = 1 - gy, wy = gx : el grid vuelve a cubrir
  // [0,1]x[0,1] del costmap y (0.05,0.05) cae en (0.95,0.05) = celda (9,0).
  paintMaxFromGrid(g, tf, master, 0, 0, 10, 10, 0);
  EXPECT_EQ(master.getCost(9, 0), 254);
  EXPECT_EQ(master.getCost(0, 0), 0);
  EXPECT_EQ(master.getCost(5, 5), 0);
}

// (k) Lo que el grid no cubre sigue desconocido aunque el umbral este activo:
// el marcado de libre es de lo OBSERVADO, no un borrado global.
TEST(GridPaintFreeMark, UncoveredMasterStaysUnknown)
{
  nav_msgs::msg::OccupancyGrid g;           // 5x5 celdas: solo [0,0.5]x[0,0.5]
  g.info.resolution = 0.1;
  g.info.width = 5;
  g.info.height = 5;
  g.data.assign(25, 0);
  nav2_costmap_2d::Costmap2D master(10, 10, 0.1, 0.0, 0.0, 255);
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 0);
  EXPECT_EQ(master.getCost(2, 2), 0);       // dentro del grid: libre
  EXPECT_EQ(master.getCost(7, 7), 255);     // fuera: intacto
}

// (l) Master ya en FREE_SPACE (no desconocido) con el umbral activo: occ 0 lo
// deja igual y occ > 0 si pinta su coste graduado. El umbral no puede
// convertirse en una via para saltarse la regla del maximo.
TEST(GridPaintFreeMark, FreeSpaceMasterKeepsMaxRule)
{
  auto g = makeGrid();                      // todo occ 0
  g.data[7 * 10 + 7] = 50;
  nav2_costmap_2d::Costmap2D master(10, 10, 0.1, 0.0, 0.0, 0);   // todo FREE
  paintMaxFromGrid(g, {}, master, 0, 0, 10, 10, 0);
  EXPECT_EQ(master.getCost(5, 5), 0);
  EXPECT_EQ(master.getCost(7, 7), static_cast<unsigned char>(50 * 254 / 100));
}
