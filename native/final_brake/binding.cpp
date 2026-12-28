#include "brake.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

PYBIND11_MODULE(_final_brake, m) {
  using namespace panda;
  pybind11::class_<FinalBrake, franky::Motion<Pose>, std::shared_ptr<FinalBrake>>(m, "FinalBrake")
      .def(pybind11::init<Point, Box, Box, std::vector<Point>, double>());
}
