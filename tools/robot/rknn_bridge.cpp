// Minimal ABI for the team's RK3588 single-output YOLO model. Compile against
// the same Rockchip header as the runtime; never guess struct packing in Python.
#include <cstdint>
#include <cstring>
#include "rknn_api.h"

extern "C" int model_open(rknn_context *ctx, const char *path) {
    static_assert(sizeof(*ctx) == sizeof(uint64_t));
    int rc = rknn_init(ctx, const_cast<char *>(path), 0, 0, nullptr);
    if (rc) return rc;
    rknn_input_output_num count{};
    rknn_tensor_attr input{}, output{};
    if (rknn_query(*ctx, RKNN_QUERY_IN_OUT_NUM, &count, sizeof(count)) ||
        count.n_input != 1 || count.n_output != 1 ||
        rknn_query(*ctx, RKNN_QUERY_INPUT_ATTR, &input, sizeof(input)) ||
        rknn_query(*ctx, RKNN_QUERY_OUTPUT_ATTR, &output, sizeof(output)) ||
        input.n_elems != 640*640*3 || output.n_dims != 3 ||
        output.dims[0] != 1 || output.dims[1] != 11 || output.dims[2] != 8400) {
        rknn_destroy(*ctx);
        return -1001;
    }
    return 0;
}

extern "C" int model_run(rknn_context ctx, uint8_t *rgb, float *scores) {
    rknn_input in{};
    in.buf = rgb;
    in.size = 640*640*3;
    in.type = RKNN_TENSOR_UINT8;
    in.fmt = RKNN_TENSOR_NHWC;
    int rc = rknn_inputs_set(ctx, 1, &in);
    if (rc) return rc;
    if ((rc = rknn_run(ctx, nullptr))) return rc;
    rknn_output out{};
    out.want_float = 1;
    if ((rc = rknn_outputs_get(ctx, 1, &out, nullptr))) return rc;
    if (!out.buf || out.size != 11*8400*sizeof(float)) rc = -1002;
    else std::memcpy(scores, out.buf, out.size);
    int release = rknn_outputs_release(ctx, 1, &out);
    return rc ? rc : release;
}

extern "C" int model_close(rknn_context ctx) {
    return rknn_destroy(ctx);
}
