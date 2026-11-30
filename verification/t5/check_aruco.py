from array import array
import json
import os
from pathlib import Path
from types import SimpleNamespace
import sys
import cv2
import numpy as np

sys.path.insert(0,os.environ.get('ARUCO_MODULE_DIR',str(Path(__file__).resolve().parents[2]/'t5')))
from aruco_detector import MarkerDetector,image_gray
detector=MarkerDetector()
dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
def marker(identifier,size):
 if hasattr(cv2.aruco,'generateImageMarker'):
  return cv2.aruco.generateImageMarker(dictionary,identifier,size)
 return cv2.aruco.drawMarker(dictionary,identifier,size)
samples=[]
for identifier in range(50):
 for size in [18,24,40,80]:
  image=np.full((400,464),230,np.uint8)
  image[140:140+size,180:180+size]=marker(identifier,size)
  result=detector.detect(image)
  samples.append({'id':identifier,'pixels':size,'correct':result==[identifier],'found':result})
assert all(s['correct'] for s in samples),[s for s in samples if not s['correct']][:10]
rng=np.random.default_rng(1284)
negatives=[np.full((400,464),v,np.uint8) for v in [0,127,255]]
negatives += [rng.integers(0,256,(400,464),dtype=np.uint8) for _ in range(10)]
assert all(detector.detect(image)==[] for image in negatives)
images=[]
for identifier in [3,7]:
 image=np.full((120,180),255,np.uint8)
 image[20:100,50:130]=marker(identifier,80)
 rgb=cv2.cvtColor(image,cv2.COLOR_GRAY2RGB)
 rows=np.pad(rgb.reshape(120,540),((0,0),(0,7)),constant_values=19)
 message=SimpleNamespace(encoding='rgb8',height=120,width=180,step=547,data=array('B',rows.reshape(-1)))
 decoded=image_gray(message)
 assert np.array_equal(image,decoded)
 images.append(detector.detect(decoded))
images.append(detector.detect(np.full((120,180),255,np.uint8)))
assert images==[[3],[7],[]],images
summary={'opencv':cv2.__version__,'generated_marker_cases':len(samples),'correct_marker_cases':sum(s['correct'] for s in samples),'negative_cases':len(negatives),'false_positive_cases':0,'padded_rgb_stride_check':True,'consecutive_frame_ids':images}
print(json.dumps(summary))
Path(os.environ.get('ARUCO_CHECK_OUTPUT',str(Path(__file__).with_name('aruco-synthetic.reproduced.json')))).write_text(json.dumps(summary,indent=2)+'\n')
