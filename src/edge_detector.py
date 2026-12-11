"""YOLO inference for person tracking, object snapshots and the GPU paper tracker."""
import ast

import numpy as np
from PIL import Image
from follow_settings import SETTINGS


class _YoloDetector:
    def __init__(self, model, threads, providers=None):
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        self.session = ort.InferenceSession(str(model), sess_options=options,
                                            providers=providers or ['CPUExecutionProvider'])
        info = self.session.get_inputs()[0]
        self.input = info.name
        self.height, self.width = info.shape[-2:]

    def _predict(self, blob):
        return self.session.run(None, {self.input: blob})[0]

    def _boxes(self, image, class_count, confidence, iou_threshold, only_class=None):
        scale = min(self.width / image.width, self.height / image.height)
        size = round(image.width * scale), round(image.height * scale)
        left, top = (self.width - size[0]) // 2, (self.height - size[1]) // 2
        canvas = Image.new('RGB', (self.width, self.height), (114, 114, 114))
        canvas.paste(image.convert('RGB').resize(size, Image.Resampling.BILINEAR), (left, top))
        blob = np.ascontiguousarray(np.asarray(canvas, dtype=np.float32).transpose(2, 0, 1)[None] / 255.)
        prediction = self._predict(blob)
        if prediction.ndim != 3 or prediction.shape[:2] != (1, 4 + class_count):
            raise ValueError(f'Expected [1, {4 + class_count}, anchors], got {prediction.shape}')
        output = prediction[0].T
        classes = output[:, 4:].argmax(axis=1)
        scores = (output[:, 4 + only_class] if only_class is not None
                  else output[np.arange(len(output)), 4 + classes])
        keep = scores >= confidence
        if only_class is not None:
            keep &= classes == only_class
        classes = classes[keep]
        scores = scores[keep]
        centers, radii = output[keep, :2], output[keep, 2:4] / 2
        boxes = np.concatenate((centers - radii, centers + radii), axis=1)
        areas = (boxes[:, 2:] - boxes[:, :2]).prod(axis=1)
        order = np.argsort(-scores)
        detections = []
        while order.size and len(detections) < 50:
            best, rest = order[0], order[1:]
            box = (boxes[best] - [left, top, left, top]) / scale
            box = np.clip(box, 0, [image.width, image.height, image.width, image.height])
            if box[2] > box[0] and box[3] > box[1]:
                detections.append((int(classes[best]), {'confidence': float(scores[best]), 'xyxy': box.tolist()}))
            overlap = np.maximum(0, np.minimum(boxes[best, 2:], boxes[rest, 2:]) -
                                 np.maximum(boxes[best, :2], boxes[rest, :2])).prod(axis=1)
            iou = overlap / np.maximum(areas[best] + areas[rest] - overlap, 1e-6)
            order = rest[(classes[rest] != classes[best]) | (iou <= iou_threshold)]
        return detections


class Detector(_YoloDetector):
    def __init__(self, model, settings=SETTINGS):
        super().__init__(model, threads=2)
        self.cfg = settings

    def detect(self, image):
        return [box for _, box in self._boxes(image, 80, self.cfg.detection_min_confidence,
                                               self.cfg.detection_nms_iou, only_class=0)]


class FloorObjectDetector(_YoloDetector):
    names = ('Bottle', 'Candy', 'Paper', 'Paper_Cup', 'Shoe')

    def __init__(self, model, providers=None):
        super().__init__(model, threads=1, providers=providers)
        names = self.session.get_modelmeta().custom_metadata_map.get('names', '{}')
        if ast.literal_eval(names) != dict(enumerate(self.names)):
            raise ValueError('Object model class names do not match the deployment')

    def detect(self, image):
        return [dict(box, label=self.names[class_id]) for class_id, box in
                self._boxes(image, len(self.names), confidence=.25, iou_threshold=.45)]

    def paper_candidates(self, image):
        return [box for _, box in self._boxes(image, len(self.names), confidence=.12, iou_threshold=.45,
                                               only_class=self.names.index('Paper'))]
