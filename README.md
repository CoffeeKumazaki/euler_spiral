# Euler Spiral

An Euler spiral (clothoid) is a curve whose curvature changes linearly with its curve length.

This library provides the following functions.
- calculate the endpoint of Euler spiral at given length with given curvature deviation.

  ```cpp
  struct SpiralPoint {
    double x, y, t;
  };

  SpiralPoint getEndPoint(double length, double dCurv, double initCurv = 0.0, double initX = 0.0, double initY = 0.0, double initTheta = 0.0);
  ```
- estimate suitable parameters for Euler spiral, `length`, `initial curvature` and `curvature deviation` from given two points and directions at them.

  ```cpp
  struct SpiralParameter {
    double length;
    double initCurv;
    double dCurv;
  };

  SpiralParameter getParameter(const SpiralPoint& start, const SpiralPoint& goal, SpiralParameter* init = nullptr, std::size_t maxItrNum = 100000);
  ```

  `fitParameter` does the same and also returns whether it converged and the distance to the goal.

  ```cpp
  SpiralFitResult fitParameter(const SpiralPoint& start, const SpiralPoint& goal, std::size_t maxItrNum = 100);
  ```

  Headings are given in radians from the x axis and are equivalent modulo 2π. The total turning angle is the difference of the two headings after each is normalized internally to (-π, π] around the direction from start to goal.
- connect two points and directions with two arcs. `INVALID` is returned if there is no solution.

  ```cpp
  ShapeType calcBiarcSolution(const SpiralPoint& start, const SpiralPoint& goal, SpiralParameter& p1, SpiralParameter& p2);
  ```

  #### \<demo\>


  ![demo](demo/demo.png)
  ![demo](demo/demo.gif)

## use as a submodule

```cmake
add_subdirectory(lib/euler_spiral)
target_link_libraries(your_target euler_spiral::euler_spiral)
```

## build & run demo

```
$ mkdir build
$ cd build
$ cmake ../test
$ make
$ ctest
```

The GUI demo requires OpenGL, GLEW and GLFW. Add `-DEULER_SPIRAL_BUILD_GUI=ON` to build it.

## reference

- *G1 fitting with clothoids.*  
  Enrico Bertolazzi and Marco Frego. 2015.  
  Math. Methods Appl. Sci. 38, 5, 881–897.  
  DOI:https://doi.org/10.1002/mma.3114
- *Euler Spiral for Shape Completion.*  
  Benjamin B. Kimia, Ilana Frankel, and Ana-Maria Popescu. 2003.  
  Int. J. Comput. Vision 54, 1–3 (August-September 2003), 157–180.  
  DOI:https://doi.org/10.1023/A:1023713602895
