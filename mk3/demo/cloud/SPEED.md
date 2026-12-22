# How fast is the rented GPU?

Colab, Tesla T4 (15 GB, driver 580.82, OptiX), Blender 5.0.1, scene of commit c9a7d91 without robot and people. Seconds per frame, 22 December 2026:

| View | 1280x720, 64 | 1280x720, 192 | 1920x1080, 64 | 1920x1080, 192 |
|---|---|---|---|---|
| stairs | 7.7 | 19.7 | 17.7 | 45.1 |
| square | 8.3 | 19.8 | 19.6 | 43.8 |
| lobby | 9.5 | 27.9 | 21.8 | 62.1 |
| kerb | 8.1 | 20.9 | 18.2 | 46.1 |

(64 and 192 = samples per pixel at most; adaptive, noise threshold 0.02, OpenImageDenoise.) Largest GPU memory: 3.5 GB (3493 MB). Setup from nothing: under 5 minutes.
Cost: 1.32 units per hour; a machine with 8 processor cores and 50 GB costs 0.26. An L4 was not to be had (error 503).
