#include <cassert>
#include "servo.hpp"

int main() {
  example::Servo axis{-1, 1, .5};
  assert(!axis.accepts(NAN) && !axis.accepts(1.01) && axis.accepts(-1));
  axis.anchor(.25);
  axis.target = -.125;
  assert(axis.advance(.5) == 0);
  assert(axis.advance(.5) == -.125);
  axis.anchor(.5);
  assert(axis.advance(.1) == .5);
}
