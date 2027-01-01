"""Bounded CARLA lap video capture and host resource sampling."""
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import tempfile
import threading
import time

import cv2
import numpy as np
import psutil


def _query_nvidia(*args):
    try:
        result = subprocess.run(["nvidia-smi", *args, "--format=csv,noheader,nounits"],
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                text=True, timeout=2, check=True)
    except (OSError, subprocess.SubprocessError):
        return []
    return [[part.strip() for part in line.split(",")]
            for line in result.stdout.splitlines() if line.strip()]


def _numeric(value):
    try:
        number = float(value)
        return number if math.isfinite(number) else None
    except (ValueError, TypeError):
        return None


def _carla_process():
    for proc in psutil.process_iter(["name", "cmdline"]):
        try:
            command = proc.info.get("cmdline") or []
            if not command:
                continue
            if Path(command[0]).name == "CarlaUnreal-Linux-Shipping":
                return proc
        except (OSError, psutil.Error):
            continue
    return None


def _process_readings(process, prefix):
    if process is None:
        return {}
    try:
        with process.oneshot():
            return {
                f"{prefix}_cpu_percent": process.cpu_percent(interval=None),
                f"{prefix}_rss_mib": process.memory_info().rss / 1048576,
                f"{prefix}_threads": process.num_threads(),
            }
    except psutil.Error:
        return {}


class ResourceSampler:
    """Samples once per wall-clock second. Does not shell out on the control loop."""

    def __init__(self, interval=1., gpu_index=0):
        self.interval = max(float(interval), .20)
        self.gpu_index = int(gpu_index)
        self.started = time.monotonic()
        self.samples = []
        self.pipeline = psutil.Process()
        self.carla = _carla_process()
        self.encoder_process = None
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self._sample_loop, daemon=True)
        self.worker.start()

    def _sample_loop(self):
        self.pipeline.cpu_percent(interval=None)
        if self.carla:
            try:
                self.carla.cpu_percent(interval=None)
            except psutil.Error:
                self.carla = None
        psutil.cpu_percent(interval=None)
        while not self.stop.wait(self.interval):
            values = {
                "wall_seconds": time.monotonic()-self.started,
                "host_cpu_percent": psutil.cpu_percent(interval=None),
            }
            values.update(_process_readings(self.pipeline, "integrated_python_talos"))
            values.update(_process_readings(self.carla, "carla_server"))
            values.update(_process_readings(self.encoder_process, "ffmpeg_encoder"))
            gpu = _query_nvidia(f"--id={self.gpu_index}",
                                "--query-gpu=uuid,utilization.gpu,memory.used,memory.total,power.draw")
            if gpu and len(gpu[0]) == 5:
                uuid, *numeric = gpu[0]
                for name, value in zip(("gpu_device_util_percent","gpu_device_vram_used_mib",
                                        "gpu_device_vram_total_mib","gpu_device_power_w"),numeric):
                    value = _numeric(value)
                    if value is not None:
                        values[name] = value
                compute = _query_nvidia(f"--id={self.gpu_index}",
                                        "--query-compute-apps=gpu_uuid,pid,used_gpu_memory")
                for row in compute:
                    if len(row)!=3 or row[0]!=uuid:
                        continue
                    used = _numeric(row[2])
                    if used is None:
                        continue
                    if row[1]==str(self.pipeline.pid):
                        values["integrated_python_talos_compute_vram_mib"] = used
                    if self.carla and row[1]==str(self.carla.pid):
                        values["carla_server_compute_vram_mib"] = used
            self.samples.append(values)

    def close(self):
        self.stop.set()
        self.worker.join()
        observations = {}
        for key in sorted({k for row in self.samples for k in row} - {"wall_seconds"}):
            values = [r[key] for r in self.samples if key in r]
            observations[key] = {
                "count": len(values),
                "mean": float(np.mean(values)),
                "p50": float(np.percentile(values, 50)),
                "p95": float(np.percentile(values, 95)),
                "max": float(np.max(values)),
            }
        return {
            "sampling_period_seconds": self.interval,
            "integrated_python_talos_pid": self.pipeline.pid,
            "carla_server_pid": self.carla.pid if self.carla else None,
            "ffmpeg_encoder_pid": self.encoder_process.pid if self.encoder_process else None,
            "logical_cpu_count": psutil.cpu_count(),
            "gpu_device_index": self.gpu_index,
            "scope": {
                "integrated_python_talos": "Whole Python process with Talos FFI, sensors, models, planning and recording producer. No Talos-only isolation.",
                "process_cpu": "100% = one fully utilized logical core; can exceed 100%.",
                "gpu_device": "nvidia-smi full GPU including CARLA rendering, TensorRT, display and other tasks.",
                "compute_vram": "Visible compute-application memory only; missing data is not zero and does not include full graphics allocations.",
                "encoder": "The ffmpeg child process is not part of integrated Python/Talos CPU or RSS.",
            },
            "observations": observations,
            "samples": self.samples,
        }


def _fitted(image, width, height):
    background = np.zeros((height,width,3),np.uint8)
    if image is None:
        cv2.putText(background,"No matched frame",(20,height//2),
                    cv2.FONT_HERSHEY_SIMPLEX,.65,(210,210,210),1,cv2.LINE_AA)
        return background
    if image.dtype != np.uint8 or image.ndim!=3 or image.shape[2]!=3 or min(image.shape[:2])<1:
        raise ValueError("Recording input must be BGR uint8")
    ratio=min(width/image.shape[1],height/image.shape[0])
    tw,th=max(1,round(image.shape[1]*ratio)),max(1,round(image.shape[0]*ratio))
    img=cv2.resize(image,(tw,th),interpolation=cv2.INTER_AREA if ratio<1 else cv2.INTER_LINEAR)
    x,y=(width-tw)//2,(height-th)//2
    background[y:y+th,x:x+tw]=img
    return background


class LapRecording:
    """Records real images, side-by-side with a perception pane and telemetry."""

    def __init__(self,path,fps=20,width=1280,height=576,gpu_index=0):
        self.path=Path(path)
        self.path.parent.mkdir(parents=True,exist_ok=True)
        self.fps=float(fps)
        self.width,self.height=int(width),int(height)
        if self.fps<=0 or self.width<320 or self.height<240 or self.width%2 or self.height%2:
            raise ValueError("Expected positive fps and even video dimensions")
        self.started=time.monotonic()
        self.q=queue.Queue(maxsize=8)
        self.offered=self.written=self.dropped=0
        self.closed=False
        self.error=None
        self.resources=ResourceSampler(gpu_index=gpu_index)
        self.log=tempfile.TemporaryFile()
        try:
            self.encoder=subprocess.Popen(
                ["ffmpeg","-nostdin","-loglevel","error","-y","-f","rawvideo",
                 "-pixel_format","bgr24","-video_size",f"{width}x{height}",
                 "-framerate",str(self.fps),"-i","pipe:0","-an","-c:v","libx264",
                 "-threads","2","-preset","veryfast","-crf","21",
                 "-pix_fmt","yuv420p","-g",str(max(1,round(self.fps*2))),
                 "-movflags","+frag_keyframe+empty_moov+default_base_moof",str(self.path)],
                stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=self.log)
        except BaseException:
            self.resources.close()
            self.log.close()
            raise
        try:
            self.resources.encoder_process=psutil.Process(self.encoder.pid)
            self.resources.encoder_process.cpu_percent(interval=None)
        except psutil.Error:
            pass
        self.worker=threading.Thread(target=self._run_encoder,daemon=True)
        self.worker.start()

    def _run_encoder(self):
        try:
            while True:
                msg=self.q.get()
                if msg is None:
                    break
                first,second,telemetry=msg
                frame=self._render(first,second,telemetry)
                self.encoder.stdin.write(memoryview(frame).cast("B"))
                self.written+=1
        except (OSError, ValueError, cv2.error) as error:
            self.error=str(error)
        finally:
            try:
                self.encoder.stdin.close()
            except OSError:
                pass

    def _render(self, first, second, telemetry):
        heading,panel_h=43,self.height-121
        img=np.empty((self.height,self.width,3),np.uint8)
        img[:]=(30,37,42)
        half=self.width//2
        img[heading:heading+panel_h,:half]=_fitted(first,half,panel_h)
        img[heading:heading+panel_h,half:]=_fitted(second,half,panel_h)
        font=cv2.FONT_HERSHEY_SIMPLEX
        for text,x in (("CARLA 1.0  |  real external RGB",12),
                       ("Talos  |  measured perception",half+12)):
            cv2.putText(img,text,(x,28),font,.62,(235,240,244),1,cv2.LINE_AA)
        items=[]
        for key,value in telemetry.items():
            if isinstance(value,float):
                value=f"{value:.2f}"
            elif not isinstance(value,(str,int,bool)):
                continue
            items.append(f"{key}: {value}")
        rows=[]
        line=""
        for item in items:
            temp=f"{line}   |   {item}" if line else item
            if cv2.getTextSize(temp,font,.56,1)[0][0]>self.width-24 and line:
                rows.append(line)
                line=item
            else:
                line=temp
        if line:
            rows.append(line)
        for index,row in enumerate(rows[:3]):
            cv2.putText(img,row,(12,heading+panel_h+20+index*22),font,.56,
                        (229,234,237),1,cv2.LINE_AA)
        return img

    def write(self,spectator_bgr,perception_bgr,telemetry=None):
        if self.closed:
            raise RuntimeError("Recording is already closed")
        self.offered+=1
        if spectator_bgr is None or self.error or self.q.full():
            self.dropped+=1
            return False
        try:
            self.q.put_nowait((spectator_bgr.copy(),
                               perception_bgr.copy() if perception_bgr is not None else None,
                               dict(telemetry or {})))
        except queue.Full:
            self.dropped+=1
            return False
        return True

    def close(self):
        if self.closed:
            return self.report
        self.closed=True
        while self.worker.is_alive():
            try:
                self.q.put(None,timeout=.10)
                break
            except queue.Full:
                continue
        self.worker.join()
        status=self.encoder.wait()
        self.log.seek(0)
        encoding_log=self.log.read().decode(errors="replace").strip()
        self.log.close()
        report=self.resources.close()
        report["video"]={
            "path":str(self.path),"fps":self.fps,"width":self.width,"height":self.height,
            "frames_offered":self.offered,"frames_written":self.written,"frames_dropped":self.dropped,
            "duration_seconds":self.written/self.fps,"encoder_exit_code":status,
            "error":self.error or encoding_log or None,
            "clock": "Fixed encoded fps; dropped frames are counted and shorten the clip.",
        }
        self.path.with_suffix(".resources.json").write_text(json.dumps(report,indent=2))
        self.report=report
        return report
