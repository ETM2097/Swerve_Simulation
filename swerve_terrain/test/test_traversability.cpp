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

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>
#include <string>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <grid_map_core/iterators/CircleIterator.hpp>
#include "swerve_terrain/traversability.hpp"

using swerve_terrain::TraversabilityParams;
using swerve_terrain::computeTraversability;
using swerve_terrain::hazardToCost;

static grid_map::GridMap makeMap()
{
  grid_map::GridMap m({"elevation"});
  m.setFrameId("odom");
  m.setGeometry(grid_map::Length(4.0, 4.0), 0.08);
  return m;
}

TEST(HazardToCost, Anchors)
{
  EXPECT_DOUBLE_EQ(hazardToCost(0.0, 0.6), 0.0);
  EXPECT_DOUBLE_EQ(hazardToCost(1.0, 0.6), 254.0);
  EXPECT_DOUBLE_EQ(hazardToCost(2.0, 0.6), 254.0);
  EXPECT_NEAR(hazardToCost(0.6, 0.6), 40.0, 1e-9);
  EXPECT_LT(hazardToCost(0.3, 0.6), 40.0);
  EXPECT_GT(hazardToCost(0.8, 0.6), 40.0);
  EXPECT_LT(hazardToCost(0.99, 0.6), 254.0);
}

TEST(Traversability, FlatIsFree)
{
  auto m = makeMap();
  m["elevation"].setConstant(0.3);
  computeTraversability(m, {});
  grid_map::Index c;
  m.getIndex(grid_map::Position(0.0, 0.0), c);
  EXPECT_NEAR(m.at("slope", c), 0.0, 1e-6);
  EXPECT_NEAR(m.at("cost", c), 0.0, 1e-6);
}

TEST(Traversability, LethalRamp)
{
  auto m = makeMap();
  const double slope = std::tan(35.0 * M_PI / 180.0);   // 35 deg > 28 letal
  for (grid_map::GridMapIterator it(m); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    m.getPosition(*it, p);
    m.at("elevation", *it) = slope * p.x();
  }
  computeTraversability(m, {});
  grid_map::Index c;
  m.getIndex(grid_map::Position(0.0, 0.0), c);
  EXPECT_NEAR(m.at("slope", c), 35.0 * M_PI / 180.0, 0.03);
  EXPECT_DOUBLE_EQ(m.at("cost", c), 254.0);
}

TEST(Traversability, ModerateRampIsGraded)
{
  auto m = makeMap();
  const double slope = std::tan(18.0 * M_PI / 180.0);   // 18 deg < 28
  for (grid_map::GridMapIterator it(m); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    m.getPosition(*it, p);
    m.at("elevation", *it) = slope * p.x();
  }
  computeTraversability(m, {});
  grid_map::Index c;
  m.getIndex(grid_map::Position(0.0, 0.0), c);
  EXPECT_GT(m.at("cost", c), 0.0);
  EXPECT_LT(m.at("cost", c), 254.0);
}

TEST(Traversability, StepIsLethal)
{
  auto m = makeMap();
  for (grid_map::GridMapIterator it(m); !it.isPastEnd(); ++it) {
    grid_map::Position p;
    m.getPosition(*it, p);
    m.at("elevation", *it) = (p.x() > 0.0) ? 0.15 : 0.0;   // escalon 0.15 > 0.12
  }
  computeTraversability(m, {});
  grid_map::Index c;
  m.getIndex(grid_map::Position(0.04, 0.0), c);   // celda junto al borde
  EXPECT_DOUBLE_EQ(m.at("cost", c), 254.0);
}

TEST(Traversability, UnknownStaysUnknown)
{
  auto m = makeMap();
  m["elevation"].setConstant(NAN);
  grid_map::Index c;
  m.getIndex(grid_map::Position(0.0, 0.0), c);
  m.at("elevation", c) = 0.0;    // una celda valida aislada: < min_neighbors
  computeTraversability(m, {});
  EXPECT_TRUE(std::isnan(m.at("cost", c)));
  grid_map::Index c2;
  m.getIndex(grid_map::Position(1.0, 1.0), c2);
  EXPECT_TRUE(std::isnan(m.at("cost", c2)));
}

// --- Tarea D2 / Step 2: los perfiles REALES producen coste finito -----------
//
// La Task 14 descubrio por casualidad que slope_window 0.24 a 0.10 m/celda da
// 5 vecinos frente a min_neighbors 6, y que eso deja el mapa global ENTERO en
// NaN sin un solo mensaje. Nada lo impedia: ningun test tocaba la
// configuracion que se despliega, solo valores escritos a mano en el test.
//
// Por eso estos tests LEEN LOS YAML que instala el paquete en vez de repetir
// sus numeros: un test con los valores copiados seguiria verde justo cuando
// alguien edita el YAML mal, que es el fallo que se quiere cazar. La
// resolucion sale de elevation_mapping.yaml, porque el defecto no esta en la
// ventana ni en la resolucion por separado sino en su combinacion.

namespace
{

/// Bloque `ros__parameters` del fichero, sea cual sea la clave raiz (nombre de
/// nodo o comodin `/**`). Exige que haya exactamente una.
YAML::Node rosParams(const std::string & file)
{
  YAML::Node root = YAML::LoadFile(std::string(SWERVE_TERRAIN_CONFIG_DIR) + "/" + file);
  EXPECT_EQ(root.size(), 1u) << file << ": se esperaba una unica clave raiz";
  YAML::Node params = root.begin()->second["ros__parameters"];
  EXPECT_TRUE(params.IsMap()) << file << ": sin bloque ros__parameters";
  return params;
}

struct Profile
{
  TraversabilityParams p;
  double resolution;
  double min_finite_ratio;
};

/// Perfil tal y como se despliega: parametros de su YAML y resolucion del mapa
/// de elevacion que lo alimenta.
Profile loadProfile(const std::string & file, bool global)
{
  const YAML::Node t = rosParams(file);
  const YAML::Node e = rosParams("elevation_mapping.yaml");
  Profile prof;
  prof.p.slope_window = t["slope_window"].as<double>();
  prof.p.step_window = t["step_window"].as<double>();
  prof.p.lethal_slope = t["lethal_slope_deg"].as<double>() * M_PI / 180.0;
  prof.p.lethal_step = t["lethal_step"].as<double>();
  prof.p.lethal_roughness = t["lethal_roughness"].as<double>();
  prof.p.soft_knee = t["soft_knee"].as<double>();
  prof.p.min_neighbors = t["min_neighbors"].as<int>();
  prof.min_finite_ratio = t["min_finite_ratio"].as<double>();
  prof.resolution = global ?
    e["global_map"]["resolution"].as<double>() : e["resolution"].as<double>();
  return prof;
}

/// Celdas que devuelve CircleIterator con ese radio: el estencil REAL, que
/// depende de la resolucion y no del valor en metros del YAML.
/// Centrado en el CENTRO DE UNA CELDA, como hace computeTraversability: el
/// centro del mapa cae en una esquina entre celdas cuando el numero de celdas
/// es par, y ahi el estencil sale distinto (4 en vez de 5, medido).
size_t stencilCells(const grid_map::GridMap & map, double radius)
{
  grid_map::Index c;
  map.getIndex(map.getPosition(), c);
  grid_map::Position centre;
  map.getPosition(c, centre);
  size_t n = 0;
  for (grid_map::CircleIterator it(map, centre, radius); !it.isPastEnd(); ++it) {
    ++n;
  }
  return n;
}

/// Terreno de prueba enteramente observado: plano suave con una roca gaussiana
/// de 0.30 m. Cubre los dos extremos que interesan -- celdas que deben salir
/// con coste finito y celdas que deben salir letales.
grid_map::GridMap makeTerrain(double resolution)
{
  grid_map::GridMap m({"elevation"});
  m.setFrameId("odom");
  m.setGeometry(grid_map::Length(6.0, 6.0), resolution);
  for (grid_map::GridMapIterator it(m); !it.isPastEnd(); ++it) {
    grid_map::Position q;
    m.getPosition(*it, q);
    const double r2 = q.x() * q.x() + q.y() * q.y();
    m.at("elevation", *it) = 0.02 * q.x() + 0.30 * std::exp(-r2 / (2.0 * 0.15 * 0.15));
  }
  return m;
}

void checkProfile(const Profile & prof, const char * label)
{
  SCOPED_TRACE(label);
  auto m = makeTerrain(prof.resolution);

  // (1) El estencil del ajuste de plano debe llegar a min_neighbors. Es EL
  // fallo de la Task 14, y aqui se comprueba con el iterador real.
  const size_t slope_n = stencilCells(m, prof.p.slope_window / 2.0);
  EXPECT_GE(static_cast<int>(slope_n), prof.p.min_neighbors)
    << "slope_window " << prof.p.slope_window << " a " << prof.resolution
    << " m/celda da " << slope_n << " vecinos < min_neighbors "
    << prof.p.min_neighbors << ": el mapa entero saldria NaN";

  // (2) El estencil del escalon debe ser al menos la cruz completa (5). Con 1
  // celda el criterio queda anulado (max==min==0, medido en la Task 15); con
  // 3 o 4 esta en el borde exacto de la comparacion de flotantes, que es la
  // misma trampa con otro disfraz.
  const size_t step_n = stencilCells(m, prof.p.step_window / 2.0);
  EXPECT_GE(step_n, 5u)
    << "step_window " << prof.p.step_window << " a " << prof.resolution
    << " m/celda da " << step_n << " celdas: criterio de escalon degenerado";

  // (3) Y el resultado de verdad: coste finito en la practica totalidad del
  // area observada (solo el borde del mapa se queda sin estencil completo).
  computeTraversability(m, prof.p);
  const auto n_elev = static_cast<double>(m["elevation"].array().isFinite().count());
  const auto n_cost = static_cast<double>(m["cost"].array().isFinite().count());
  ASSERT_GT(n_elev, 0.0);
  const double ratio = n_cost / n_elev;
  EXPECT_GE(ratio, 0.85)
    << "solo " << n_cost << " de " << n_elev << " celdas observadas con coste finito";
  EXPECT_GT(ratio, prof.min_finite_ratio)
    << "por debajo del umbral con el que el propio nodo avisa";

  // (4) Los criterios estan vivos: la roca de 0.30 m sale letal. maxCoeff a
  // secas contamina con los NaN del borde (el primer elemento ya es NaN y toda
  // comparacion posterior con el es falsa), asi que se sustituyen por -1.
  const float max_cost = m["cost"].array().isFinite().select(m["cost"].array(), -1.0f).maxCoeff();
  EXPECT_EQ(max_cost, 254.0f) << "la roca de 0.30 m no llega a letal";
}

}  // namespace

TEST(TraversabilityProfiles, LocalYamlProducesFiniteCost)
{
  checkProfile(loadProfile("traversability.yaml", false), "perfil local");
}

TEST(TraversabilityProfiles, GlobalYamlProducesFiniteCost)
{
  checkProfile(loadProfile("traversability_global.yaml", true), "perfil global");
}
