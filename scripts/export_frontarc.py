"""Export the FrontArc depth policy from a compatible, trusted state dict."""
import argparse
from pathlib import Path
import numpy as np
import onnx
import onnxruntime as ort
import torch
from torch import nn


def convolution(cin, cout, kernel, stride=1):
    return nn.Conv2d(cin, cout, kernel, stride=stride, padding=kernel//2, bias=False)


class Residual(nn.Module):
    def __init__(self, cin, cout, stride):
        super().__init__()
        self.conv1 = convolution(cin, cout, 3, stride)
        self.bn1 = nn.BatchNorm2d(cout)
        self.conv2 = convolution(cout, cout, 3)
        self.bn2 = nn.BatchNorm2d(cout)
        self.downsample = nn.Sequential(convolution(cin, cout, 1, stride),
                                        nn.BatchNorm2d(cout)) if stride == 2 else nn.Identity()

    def forward(self, x):
        y = torch.relu(self.bn1(self.conv1(x)))
        return torch.relu(self.bn2(self.conv2(y)) + self.downsample(x))


class FrontArcNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv1 = convolution(1, 64, 7, 2)
        self.bn1 = nn.BatchNorm2d(64)
        cin = 64
        for i, cout in enumerate((64, 128, 256, 512), 1):
            setattr(self, f'layer{i}', nn.Sequential(Residual(cin, cout, 2), Residual(cout, cout, 1)))
            cin = cout
        self.output_layer = convolution(cin, 64, 1)
        self.frontarc_head = nn.Sequential(nn.Conv2d(73, 256, 1), nn.ReLU(),
                                           nn.Conv2d(256, 256, 1), nn.ReLU(),
                                           nn.Conv2d(256, 10, 1))

    def forward(self, depth, obs):
        x = torch.relu(self.bn1(self.conv1(depth)))
        x = self.layer4(self.layer3(self.layer2(self.layer1(x))))
        result = self.frontarc_head(torch.cat([obs, self.output_layer(x)], dim=1))
        return torch.tanh(result[:, :9]), nn.functional.softplus(result[:, 9])


def canonical(key):
    # Accept previous checkpoints with a nested image encoder and a named head.
    if '_head.model.' in key:
        return 'frontarc_head.' + key.split('_head.model.', 1)[1]
    return key.removeprefix('image_backbone.cnn.')


@torch.inference_mode()
def export(checkpoint, output):
    net = FrontArcNet().eval()
    state = torch.load(checkpoint, map_location='cpu', weights_only=True)
    net.load_state_dict({canonical(k): v for k, v in state.items()}, strict=True)
    output.mkdir(parents=True, exist_ok=True)
    model = output / 'frontarc.onnx'
    torch.onnx.export(net, (torch.zeros(1, 1, 96, 160), torch.zeros(1, 9, 3, 5)),
                      str(model), input_names=['depth', 'obs'], output_names=['endstate', 'score'],
                      opset_version=17, dynamo=False)
    onnx.checker.check_model(str(model))
    session = ort.InferenceSession(str(model), providers=['CPUExecutionProvider'])
    rng = np.random.default_rng(743)
    for i in range(8):
        inputs = dict(depth=rng.random((1, 1, 96, 160), dtype=np.float32),
                      obs=rng.uniform(-1, 1, (1, 9, 3, 5)).astype(np.float32))
        expected = [x.numpy() for x in net(*(torch.from_numpy(x) for x in inputs.values()))]
        for actual, reference in zip(session.run(None, inputs), expected):
            np.testing.assert_allclose(actual, reference, rtol=1e-4, atol=1e-5)
        if i == 0:
            np.savez(model.with_name('reference.npz'), **inputs, endstate=expected[0], score=expected[1])
    print('FrontArc PyTorch vs ONNX: 8/8 PASS')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('checkpoint', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    export(args.checkpoint, args.output)
