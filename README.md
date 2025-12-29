# Control Demo

This is an initial demo implementation of a Kalman Filter
This may expand to include extended kalman filter implementation
or maybe even a full control system using an LQR... we'll see

# Compiling Demo App

```sh
mkdir build
cd build
cmake ..
make
```

This will generate a shared library `libcontrol_demo_lib.a` and a demo application
called `control_demo` that will run a simple simulation.
