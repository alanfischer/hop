# examples/learned

How `bounce.mlp`, the net `hop::learned::simulator` runs in `demo_learned_bounce`, was made.

1. `gen_data.cpp` records hop runs of the scene (floor z = 0, walls x = ±4, sphere r = 0.5,
   restitution 0.8, no friction, 1/60 s ticks, no sleeping). Each line is
   `throw tick x z vx vz`.

       g++ -O2 -std=c++17 -I../../include gen_data.cpp -o gen_data
       ./gen_data random 1500 1 > train_many.txt
       ./gen_data random 100 99 > val.txt
       ./gen_data grid 0 0 > grid.txt

2. `train.py` fits two MLPs (4 → 256 → 256 → 4, SiLU, Adam, squared error on the
   normalized change of state per tick), one on the first 30 throws and one on all 1,500,
   and writes `weights.json`. numpy only.

       python3 train.py 120000 256 30 weights.json

3. `export_mlp.py` writes one of them in the format `include/hop/learned.h` reads.

       python3 export_mlp.py weights.json many bounce.mlp
