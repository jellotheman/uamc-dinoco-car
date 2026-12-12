"""Making pnnx's NCNN export of YOLOX loadable (T8a finding, used by the Colab notebook).

pnnx writes YOLOX's Focus stem (the space-to-depth step in front of the first convolution) as
`Split`, four `Tensor.slice` and a `Concat`, and NCNN cannot load `Tensor.slice`. The YOLOX and
YOLOv5 NCNN examples replace those six layers with one custom layer, `YoloV5Focus`, and the
detector's NCNN backend registers that layer. This function does the replacement on the text of the
`.param` file. It is the only code the notebook needs from the repository, so the notebook builder
embeds this file's source and a unit test runs it against real pnnx output.

pnnx writes the stem in one of two shapes depending on the PyTorch that made the ONNX: the official
YOLOX export gives one four-way `Split` and four slices (layout A); a fresh export with current
PyTorch (T8e) gives rows first, then columns, with three two-way `Split`s and six slices (layout B).
The `.param` text does not keep the slice attributes, so layout B is accepted only together with
`verify_focus_order`, which reads them from pnnx's own `.pnnx.param` and proves the slices are
YOLOX's Focus order (top-left, bottom-left, top-right, bottom-right).

Dependency-free on purpose (it runs in a fresh Colab or Kaggle runtime).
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
    if int(split[3]) == 2:
        return _patch_nested(lines, param_text, layers, blobs, model_input)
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


def _patch_nested(lines, param_text, layers, blobs, model_input):
    """Layout B: Splits and slices (any number) from the input to one four-input Concat. Callers must
    have run `verify_focus_order` on pnnx's own .pnnx.param: this part checks only the shape."""
    end = None
    produced = set()
    for index in range(3, len(lines)):
        fields = _fields(lines[index])
        if fields[0] == 'Concat':
            end = index
            break
        if fields[0] not in ('Split', 'Tensor.slice'):
            raise ValueError(f'layer {fields[0]} inside the Focus stem: a different pnnx layout')
        inputs = fields[4:4 + int(fields[2])]
        if any(blob != model_input and blob not in produced for blob in inputs):
            raise ValueError('a Focus stem layer reads a blob from outside the stem')
        produced.update(fields[4 + int(fields[2]):4 + int(fields[2]) + int(fields[3])])
    if end is None:
        raise ValueError('no Concat ends the Focus stem: a different pnnx layout')
    concat = _fields(lines[end])
    if int(concat[2]) != 4 or int(concat[3]) != 1 or len(set(concat[4:8])) != 4 \
            or any(blob not in produced for blob in concat[4:8]):
        raise ValueError('the Focus stem does not end in a Concat of four of its own slices')
    removed_blobs = len(produced)
    replacement = f'{FOCUS_LAYER:<24} {"focus":<24} 1 1 {model_input} {concat[4 + 4]}'
    kept = lines[:3] + [replacement] + lines[end + 1:]
    kept[1] = f'{layers - (end - 3)} {blobs - removed_blobs}'
    return '\n'.join(kept) + ('\n' if param_text.endswith('\n') else '')


def verify_focus_order(pnnx_param_text):
    """Prove from pnnx's `.pnnx.param` that the first four-input `torch.cat` joins the input's
    stride-2 patches as YOLOX's Focus does: top-left, bottom-left, top-right, bottom-right (channels).
    Follows every `Tensor.slice` (dim, start, step) from the model input. Raises ValueError otherwise."""
    state = {}      # blob -> (row offset, row step, column offset, column step)
    for line in pnnx_param_text.splitlines()[2:]:
        fields = line.split()
        if not fields:
            continue
        kind, inputs_count, outputs_count = fields[0], int(fields[2]), int(fields[3])
        inputs = fields[4:4 + inputs_count]
        outputs = fields[4 + inputs_count:4 + inputs_count + outputs_count]
        options = dict(f.split('=', 1) for f in fields[4 + inputs_count + outputs_count:] if '=' in f
                       and not f.startswith(('$', '#', '@')))
        if kind == 'pnnx.Input':
            state[outputs[0]] = (0, 1, 0, 1)
        elif kind == 'Tensor.slice' and inputs[0] in state:
            row, row_step, col, col_step = state[inputs[0]]
            start, step, dim = int(options['start']), int(options['step']), int(options['dim'])
            if dim == 2:
                state[outputs[0]] = (row + start * row_step, row_step * step, col, col_step)
            elif dim == 3:
                state[outputs[0]] = (row, row_step, col + start * col_step, col_step * step)
            else:
                raise ValueError(f'a Focus slice on dimension {dim}')
        elif kind == 'torch.cat' and len(inputs) == 4 and all(blob in state for blob in inputs):
            patches = [state[blob] for blob in inputs]
            want = [(0, 2, 0, 2), (1, 2, 0, 2), (0, 2, 1, 2), (1, 2, 1, 2)]
            if options.get('dim') != '1' or patches != want:
                raise ValueError(f'the stem joins patches {patches}, not top-left, bottom-left, top-right, '
                                 'bottom-right along channels')
            return True
    raise ValueError('no Focus stem (four stride-2 slices of the input joined by torch.cat) in the pnnx param')
