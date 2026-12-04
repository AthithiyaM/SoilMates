import argparse
import json
from pathlib import Path
from ultralytics import YOLO

def overlap(a,b):
    ix=max(0,min(a[2],b[2])-max(a[0],b[0]))
    iy=max(0,min(a[3],b[3])-max(a[1],b[1]))
    inter=ix*iy
    union=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-inter
    return inter/union if union>0 else 0

def check(weights,size):
    detector=YOLO(weights)
    split=args.mixed / 'images/test'
    labels=args.mixed / 'labels/test'
    stats=dict(positive_images=0,positive_hits=0,positive_iou50_hits=0,
               negative_images=0,negative_images_flagged=0)
    for path in sorted(split.glob('herbify_*.jpg')):
        result=detector.predict(path,device='cpu',imgsz=size,conf=.35,verbose=False)[0]
        truth=(labels/(path.stem+'.txt')).read_text().strip()
        boxes=result.boxes.xyxy.tolist()
        if truth:
            h,w=result.orig_shape
            _,x,y,bw,bh=map(float,truth.split())
            target=[(x-bw/2)*w,(y-bh/2)*h,(x+bw/2)*w,(y+bh/2)*h]
            stats['positive_images']+=1
            stats['positive_hits']+=bool(boxes)
            stats['positive_iou50_hits']+=any(overlap(box,target)>=.5 for box in boxes)
        else:
            stats['negative_images']+=1
            stats['negative_images_flagged']+=bool(boxes)
    negatives=sorted(args.other_crops.rglob('*.jpg'))
    stats['other_crop_images']=len(negatives)
    stats['other_crop_images_flagged']=sum(bool(detector.predict(
        path, device='cpu', imgsz=size, conf=.35, verbose=False)[0].boxes)
        for path in negatives)
    return stats

parser=argparse.ArgumentParser()
parser.add_argument('--mixed', type=Path, required=True)
parser.add_argument('--other-crops', type=Path, required=True)
parser.add_argument('--field-data', type=Path)
parser.add_argument('--output', type=Path, default=Path('benchmark'))
parser.add_argument('weights');parser.add_argument('--size',type=int,default=320)
parser.add_argument('--field',action='store_true')
a=parser.parse_args()
args=a
report={'image_size':a.size,'photo_threshold':.35,'photos':check(a.weights,a.size)}
if a.field:
    field=YOLO(a.weights).val(data=str(a.field_data.resolve()),
        split='test',imgsz=a.size,batch=8,device='cpu',workers=0,plots=False,
        project=str(a.output.resolve()),name='field',verbose=False)
    report['greenhouse']=dict(field.results_dict)
print(json.dumps(report,indent=2))
