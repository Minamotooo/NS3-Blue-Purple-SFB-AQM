# Implemented Files Summary

This document lists the files implemented/modified for BLUE, PURPLE, and SFB work in this code base.

## Paper

[Paper Link](https://www.researchgate.net/publication/3334841_The_BLUE_active_queue_management_algorithms)

## Simulation and Experiment

- `scratch/2105083.cc`
- `scratch/sfb-test.cc`
- `scratch/purple-test.cc`
- `scratch/blue-test.cc`

## Queue Implementations

### BLUE

- `src/traffic-control/model/blue-queue-disc.cc`
- `src/traffic-control/model/blue-queue-disc.h`

### PURPLE

- `src/traffic-control/model/purple-queue-disc.cc`
- `src/traffic-control/model/purple-queue-disc.h`

### SFB

- `src/traffic-control/model/sfb-queue-disc.cc`
- `src/traffic-control/model/sfb-queue-disc.h`

## Notes

- The simulation drivers in `scratch/` are used to run and compare AQM behavior under different traffic and topology conditions.
- The queue discipline files in `src/traffic-control/model/` contain the algorithm logic integrated with ns-3 traffic control.
