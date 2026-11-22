import numpy as np
import pytest

from mrm1_semantic_mapping.plant_density_offline import predict_primary, segmentation_masks


class Tensor:
    def __init__(self, value):
        self.value = np.asarray(value)

    def cpu(self):
        return self

    def numpy(self):
        return self.value


class Boxes:
    def __init__(self, confidences):
        self.conf = Tensor(confidences)

    def __len__(self):
        return len(self.conf.value)


class Result:
    def __init__(self, masks, confidences):
        self.boxes = Boxes(confidences)
        self.orig_img = np.zeros((4, 4, 3), dtype=np.uint8)
        self.masks = None if masks is None else type('Masks', (), {'data': Tensor(masks)})()


def test_masks_keep_box_order_and_fill_full_image():
    a = np.array([[1, 0], [0, 0]], dtype=np.uint8)
    b = np.array([[0, 0], [0, 1]], dtype=np.uint8)
    masks = segmentation_masks(Result([a, b], [0.8, 0.6]), (4, 4))
    assert len(masks) == 2
    assert masks[0][0].shape == (4, 4)
    assert masks[0][0][0, 0] and not masks[0][0][-1, -1]
    assert masks[1][0][-1, -1] and not masks[1][0][0, 0]
    assert [score for _, score in masks] == pytest.approx([0.8, 0.6])


def test_primary_prediction_resets_soil_only_filter_between_frames():
    class StatefulModel:
        def __init__(self):
            self.classes = None

        def predict(self, image, **kwargs):
            self.classes = kwargs.get('classes', self.classes)
            return [self.classes]

    model = StatefulModel()
    model.predict(None, classes=[3])
    assert predict_primary(model, None, 640, 0.25) is None
    assert model.classes is None


def test_missing_or_mismatched_masks_fail_closed():
    assert segmentation_masks(Result(None, []), (4, 4)) == []
    with pytest.raises(ValueError, match='tanpa mask'):
        segmentation_masks(Result(None, [0.9]), (4, 4))
    with pytest.raises(ValueError, match='tidak cocok'):
        segmentation_masks(Result(np.zeros((1, 2, 2)), [0.8, 0.6]), (4, 4))
