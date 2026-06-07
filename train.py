from ultralytics import YOLO

model = YOLO('yolo26s-pose.pt')
results = model.train(data='./datasets/traffic-signs/data.yaml', device=0, batch=8, flipud=0.0, fliplr=0.0)