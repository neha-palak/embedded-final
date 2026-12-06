#!/bin/bash
# Train the YOLO model on the university PBS cluster (same setup as the thesis jobs).
#
# ONCE, on the LOGIN node (has internet; compute nodes may not):
#   module load compiler/anaconda3
#   python3 -m venv ~/envs/yolo && source ~/envs/yolo/bin/activate
#   pip install ultralytics --index-url https://pypi.org/simple     # if it pulls a torch your GPU's CUDA can't run, see below
#   mkdir -p ~/emb_yolo && cd ~/emb_yolo && python3 -c "from ultralytics import YOLO; YOLO('yolov8n.pt')"   # downloads the weights now
#   copy training/train.py, training/gpu_job.sh and the data folder (zip of training/data) into ~/emb_yolo, unzip as data/
# EACH RUN:  cd ~/emb_yolo && qsub gpu_job.sh      then   tail -f live_<jobid>.log
# After:  copy ~/emb_yolo/runs/detect/train/weights/best.pt back to this repo's scripts/ (git-ignored)
#
# Your GPU's CUDA is old (compiler/cuda-11.7, arch 7.0 in the thesis jobs). If training says "no kernel image" or
# "CUDA unavailable", install a torch built for it first:  pip install torch torchvision --index-url https://download.pytorch.org/whl/cu117
#PBS -N yolo
#PBS -q gpu
#PBS -l select=1:ncpus=8
#PBS -l walltime=02:00:00
#PBS -j oe
#PBS -o pbs_yolo.log

export RUN_ID=${PBS_JOBID%%.*}
cd $HOME/emb_yolo
exec > live_${RUN_ID}.log 2>&1
module load compiler/anaconda3 compiler/cuda-11.7 compiler/gcc-9.1.0
source ~/envs/yolo/bin/activate
export YOLO_OFFLINE=1   # never try to download anything from a compute node
echo "Running on: $(hostname)   job: $PBS_JOBID   started: $(date)"
nvidia-smi
python3 -c "import torch; print('torch', torch.__version__, 'cuda available:', torch.cuda.is_available())"
python3 train.py data/data.yaml --name run_${RUN_ID}
echo "finished: $(date)   weights: runs/detect/run_${RUN_ID}/weights/best.pt"
