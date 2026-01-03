# Kalman Demo

This is an initial demo implementation of a Kalman Filter
This may expand to include extended kalman filter implementation
or maybe even a full control system using an LQR.

This is really just a learning exercise and not really meant to be a
fully functioning library/program yet.

# Compiling Demo App

```sh
mkdir build
cd build
cmake ..
make
```

This will generate a shared library `libkalman_demo_lib.a` and a demo application
called `kalman_demo` that will run a simple simulation.

