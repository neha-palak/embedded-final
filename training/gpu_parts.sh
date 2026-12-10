#!/bin/bash
# Train on the teach.py photos on the university cluster. In ~/emb_yolo: qsub training/gpu_parts.sh
#PBS -N parts
#PBS -q gpu
#PBS -l select=1:ncpus=8
#PBS -l walltime=02:00:00
#PBS -j oe
#PBS -o pbs_parts.log

cd $HOME/emb_yolo
exec > live_parts.log 2>&1
module load compiler/anaconda3 compiler/cuda-11.7 compiler/gcc-9.1.0
source ~/envs/yolo/bin/activate
export YOLO_OFFLINE=1
python3 training/train_parts.py --synth 2000 --epochs 60
