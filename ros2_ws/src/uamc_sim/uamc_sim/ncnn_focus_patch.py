"""Making pnnx's NCNN export of YOLOX loadable (T8a finding, used by the Colab notebook).

pnnx writes YOLOX's Focus stem (the space-to-depth step in front of the first convolution) as
`Split`, four `Tensor.slice` and a `Concat`, and NCNN cannot load `Tensor.slice`. The YOLOX and
YOLOv5 NCNN examples replace those six layers with one custom layer, `YoloV5Focus`, and the
detector's NCNN backend registers that layer. This function does the replacement on the text of the
`.param` file. It is the only code the notebook needs from the repository, so the notebook builder
embeds this file's source and a unit test runs it against real pnnx output.

Dependency-free on purpose (it runs in a fresh Colab runtime).
"""

FOCUS_LAYER = 'YoloV5Focus'


def _fields(line):
    return line.split()


def patch_focus_stem(param_text):
    """Return `param_text` with the Focus stem replaced by one `YoloV5Focus` layer and the header's
    layer and blob counts corrected. Text already patched is returned unchanged. Raises ValueError
    when the stem is not in the form pnnx 20261020 writes (Split of the input, four slices in
    pnnx's order, a four-input Concat)."""
    lines = param_text.splitlines()
    if len(lines) < 3 or lines[0].strip() != '7767517':
        raise ValueError('not an NCNN .param file (no 7767517 magic line)')
    if any(_fields(line)[:1] == [FOCUS_LAYER] for line in lines[2:] if line.strip()):
        return param_text
    header = lines[1].split()
    layers, blobs = int(header[0]), int(header[1])
    first = _fields(lines[2])
    if first[0] != 'Input':
        raise ValueError(f'first layer is {first[0]}, not Input')
    model_input = first[4 + int(first[2])] if int(first[3]) else None
    split = _fields(lines[3])
    if split[0] != 'Split' or split[4] != model_input:
        raise ValueError('the Focus stem is not a Split of the input: a different pnnx layout')
    split_outputs = split[5:5 + int(split[3])]
    slices = [_fields(lines[4 + i]) for i in range(4)]
    concat = _fields(lines[8])
    if len(split_outputs) != 4 or any(s[0] != 'Tensor.slice' for s in slices) or concat[0] != 'Concat' \
            or int(concat[2]) != 4:
        raise ValueError('the Focus stem is not Split, four Tensor.slice, Concat: a different pnnx layout')
    slice_outputs = [s[5] for s in slices]
    # torch.cat([top-left, bottom-left, top-right, bottom-right]): the slices come out in the order
    # 4, 3, 2, 1 of the split and are concatenated first, third, second, fourth.
    if concat[4:8] != [slice_outputs[0], slice_outputs[2], slice_outputs[1], slice_outputs[3]]:
        raise ValueError('the Focus concat order is not the one the YoloV5Focus layer implements')
    replacement = f'{FOCUS_LAYER:<24} {"focus":<24} 1 1 {model_input} {concat[4 + 4]}'
    kept = lines[:3] + [replacement] + lines[9:]
    kept[1] = f'{layers - 5} {blobs - 8}'
    return '\n'.join(kept) + ('\n' if param_text.endswith('\n') else '')
