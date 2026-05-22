#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <go2_interfaces/msg/voxel_map_compressed.hpp>

#include <wasm.h>
#include <wasmtime.h>

#include <vector>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <unordered_set>

// ---- Host callback: adjust_memory_size (import a.a) ----
static wasm_trap_t* host_adjust_memory(
    void *env, wasmtime_caller_t *caller,
    const wasmtime_val_t *args, size_t nargs,
    wasmtime_val_t *results, size_t nresults)
{
    (void)env; (void)nargs; (void)nresults;

    int32_t requested_pages = args[0].of.i32;

    // Find the exported memory "c"
    wasmtime_extern_t mem_extern;
    bool found = wasmtime_caller_export_get(caller, "c", 1, &mem_extern);
    if (!found || mem_extern.kind != WASMTIME_EXTERN_MEMORY) {
        return wasmtime_trap_new("cannot find memory 'c'", 25);
    }

    wasmtime_memory_t memory = mem_extern.of.memory;
    wasmtime_context_t *context = wasmtime_caller_context(caller);
    size_t current_size = wasmtime_memory_size(context, &memory);

    if (requested_pages > (int32_t)current_size) {
        uint64_t delta = requested_pages - current_size;
        uint64_t prev_size = 0;
        wasmtime_error_t *err = wasmtime_memory_grow(context, &memory, delta, &prev_size);
        if (err) {
            wasmtime_error_delete(err);
            results[0].kind = WASMTIME_I32;
            results[0].of.i32 = (int32_t)current_size;
            return NULL;
        }
    }

    size_t byte_size = wasmtime_memory_data_size(context, &memory);
    results[0].kind = WASMTIME_I32;
    results[0].of.i32 = (int32_t)byte_size;
    return NULL;
}

// ---- Host callback: copy_memory_region (import a.b) ----
static wasm_trap_t* host_copy_memory(
    void *env, wasmtime_caller_t *caller,
    const wasmtime_val_t *args, size_t nargs,
    wasmtime_val_t *results, size_t nresults)
{
    (void)env; (void)nargs; (void)nresults; (void)results;

    int32_t dest = args[0].of.i32;
    int32_t src  = args[1].of.i32;
    int32_t len  = args[2].of.i32;

    wasmtime_extern_t mem_extern;
    bool found = wasmtime_caller_export_get(caller, "c", 1, &mem_extern);
    if (!found || mem_extern.kind != WASMTIME_EXTERN_MEMORY) {
        return wasmtime_trap_new("cannot find memory 'c'", 25);
    }

    wasmtime_memory_t memory = mem_extern.of.memory;
    wasmtime_context_t *context = wasmtime_caller_context(caller);
    uint8_t *data = wasmtime_memory_data(context, &memory);

    memmove(data + dest, data + src, len);
    return NULL;
}

// ---- Point hash for deduplication ----
struct PointHash {
    size_t operator()(const std::array<float, 4> &p) const {
        size_t h = 0;
        for (int i = 0; i < 4; i++) {
            uint32_t bits;
            memcpy(&bits, &p[i], sizeof(float));
            h ^= std::hash<uint32_t>()(bits) + 0x9e3779b9 + (h << 6) + (h >> 2);
        }
        return h;
    }
};

class VoxelDecoderNode : public rclcpp::Node
{
public:
    VoxelDecoderNode() : Node("voxel_decoder_node")
    {
        RCLCPP_INFO(this->get_logger(), "Initializing VoxelDecoderNode...");

        // Initialize wasmtime
        if (!init_wasm()) {
            RCLCPP_FATAL(this->get_logger(), "Failed to initialize WASM runtime!");
            throw std::runtime_error("WASM init failed");
        }

        // Publisher: /point_cloud2 with SensorDataQoS (Best Effort)
        pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/point_cloud2", rclcpp::SensorDataQoS());

        // Subscriber: /utlidar/voxel_map_compressed with SensorDataQoS
        sub_ = this->create_subscription<go2_interfaces::msg::VoxelMapCompressed>(
            "/utlidar/voxel_map_compressed",
            rclcpp::SensorDataQoS(),
            std::bind(&VoxelDecoderNode::voxel_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "VoxelDecoderNode ready. Subscribed to /utlidar/voxel_map_compressed");
    }

    ~VoxelDecoderNode()
    {
        if (store_) wasmtime_store_delete(store_);
        if (module_) wasmtime_module_delete(module_);
        if (engine_) wasm_engine_delete(engine_);
    }

private:
    // ROS 2
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
    rclcpp::Subscription<go2_interfaces::msg::VoxelMapCompressed>::SharedPtr sub_;

    // WASM runtime
    wasm_engine_t *engine_ = nullptr;
    wasmtime_module_t *module_ = nullptr;
    wasmtime_store_t *store_ = nullptr;

    // WASM exports
    wasmtime_func_t func_generate_;  // export "e"
    wasmtime_func_t func_malloc_;    // export "f"
    wasmtime_func_t func_free_;      // export "g"
    wasmtime_memory_t memory_;       // export "c"

    // Pre-allocated WASM buffers (persistent across callbacks)
    int32_t wasm_decompress_buf_ = 0;   // malloc(80000)
    int32_t wasm_positions_buf_ = 0;    // malloc(2880000)
    int32_t wasm_uvs_buf_ = 0;         // malloc(1920000)
    int32_t wasm_indices_buf_ = 0;     // malloc(5760000)
    int32_t wasm_decompressed_size_ = 0; // malloc(4) for int32 output
    int32_t wasm_face_count_ = 0;       // malloc(4)
    int32_t wasm_point_count_ = 0;      // malloc(4)
    bool buffers_allocated_ = false;

    bool init_wasm()
    {
        // 1. Create engine
        engine_ = wasm_engine_new();
        if (!engine_) return false;

        // 2. Load WASM file
        const char *wasm_path =
            "/go2_webrtc_ws/install/go2_robot_sdk/share/go2_robot_sdk/external_lib/libvoxel.wasm";
        FILE *f = fopen(wasm_path, "rb");
        if (!f) {
            RCLCPP_ERROR(this->get_logger(), "Cannot open %s", wasm_path);
            return false;
        }
        fseek(f, 0, SEEK_END);
        size_t fsize = ftell(f);
        fseek(f, 0, SEEK_SET);
        std::vector<uint8_t> wasm_bytes(fsize);
        fread(wasm_bytes.data(), 1, fsize, f);
        fclose(f);

        // 3. Compile module
        wasmtime_error_t *error = wasmtime_module_new(engine_, wasm_bytes.data(), fsize, &module_);
        if (error) {
            wasmtime_error_delete(error);
            return false;
        }

        // 4. Create store
        store_ = wasmtime_store_new(engine_, NULL, NULL);
        wasmtime_context_t *context = wasmtime_store_context(store_);

        // 5. Create linker and define host functions
        wasmtime_linker_t *linker = wasmtime_linker_new(engine_);

        // Import a.a: adjust_memory_size(i32) -> i32
        {
            wasm_valtype_t *param = wasm_valtype_new_i32();
            wasm_valtype_t *result = wasm_valtype_new_i32();
            wasm_valtype_vec_t params, results;
            wasm_valtype_vec_new(&params, 1, &param);
            wasm_valtype_vec_new(&results, 1, &result);
            wasm_functype_t *ft = wasm_functype_new(&params, &results);

            error = wasmtime_linker_define_func(linker, "a", 1, "a", 1, ft,
                                                 host_adjust_memory, NULL, NULL);
            wasm_functype_delete(ft);
            if (error) { wasmtime_error_delete(error); wasmtime_linker_delete(linker); return false; }
        }

        // Import a.b: copy_memory_region(i32, i32, i32) -> void
        {
            wasm_valtype_t *ps[3] = { wasm_valtype_new_i32(), wasm_valtype_new_i32(), wasm_valtype_new_i32() };
            wasm_valtype_vec_t params, results;
            wasm_valtype_vec_new(&params, 3, ps);
            wasm_valtype_vec_new_empty(&results);
            wasm_functype_t *ft = wasm_functype_new(&params, &results);

            error = wasmtime_linker_define_func(linker, "a", 1, "b", 1, ft,
                                                 host_copy_memory, NULL, NULL);
            wasm_functype_delete(ft);
            if (error) { wasmtime_error_delete(error); wasmtime_linker_delete(linker); return false; }
        }

        // 6. Instantiate
        wasmtime_instance_t instance;
        wasm_trap_t *trap = NULL;
        error = wasmtime_linker_instantiate(linker, context, module_, &instance, &trap);
        wasmtime_linker_delete(linker);
        if (error || trap) {
            if (error) wasmtime_error_delete(error);
            if (trap) wasm_trap_delete(trap);
            return false;
        }

        // 7. Get exports
        wasmtime_extern_t ext;

        // Memory "c"
        if (!wasmtime_instance_export_get(context, &instance, "c", 1, &ext) ||
            ext.kind != WASMTIME_EXTERN_MEMORY) return false;
        memory_ = ext.of.memory;

        // generate "e"
        if (!wasmtime_instance_export_get(context, &instance, "e", 1, &ext) ||
            ext.kind != WASMTIME_EXTERN_FUNC) return false;
        func_generate_ = ext.of.func;

        // malloc "f"
        if (!wasmtime_instance_export_get(context, &instance, "f", 1, &ext) ||
            ext.kind != WASMTIME_EXTERN_FUNC) return false;
        func_malloc_ = ext.of.func;

        // free "g"
        if (!wasmtime_instance_export_get(context, &instance, "g", 1, &ext) ||
            ext.kind != WASMTIME_EXTERN_FUNC) return false;
        func_free_ = ext.of.func;

        RCLCPP_INFO(this->get_logger(), "WASM runtime initialized successfully");
        return true;
    }

    int32_t wasm_malloc(int32_t size)
    {
        wasmtime_context_t *ctx = wasmtime_store_context(store_);
        wasmtime_val_t param = { .kind = WASMTIME_I32, .of = { .i32 = size } };
        wasmtime_val_t result;
        wasm_trap_t *trap = NULL;
        wasmtime_error_t *err = wasmtime_func_call(ctx, &func_malloc_, &param, 1, &result, 1, &trap);
        if (err) { wasmtime_error_delete(err); return 0; }
        if (trap) { wasm_trap_delete(trap); return 0; }
        return result.of.i32;
    }

    void allocate_buffers()
    {
        if (buffers_allocated_) return;

        wasm_decompress_buf_    = wasm_malloc(80000);
        wasm_positions_buf_     = wasm_malloc(2880000);
        wasm_uvs_buf_           = wasm_malloc(1920000);
        wasm_indices_buf_       = wasm_malloc(5760000);
        wasm_decompressed_size_ = wasm_malloc(4);
        wasm_face_count_        = wasm_malloc(4);
        wasm_point_count_       = wasm_malloc(4);

        if (wasm_decompress_buf_ && wasm_positions_buf_ && wasm_uvs_buf_ &&
            wasm_indices_buf_ && wasm_decompressed_size_ && wasm_face_count_ && wasm_point_count_) {
            buffers_allocated_ = true;
            RCLCPP_INFO(this->get_logger(), "WASM buffers allocated successfully");
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to allocate WASM buffers!");
        }
    }

    void voxel_callback(const go2_interfaces::msg::VoxelMapCompressed::SharedPtr msg)
    {
        allocate_buffers();
        if (!buffers_allocated_) return;

        wasmtime_context_t *ctx = wasmtime_store_context(store_);
        uint8_t *heap = wasmtime_memory_data(ctx, &memory_);

        // 1. Copy compressed data into WASM heap
        int32_t input_ptr = wasm_malloc((int32_t)msg->data.size());
        if (!input_ptr) {
            RCLCPP_WARN(this->get_logger(), "Failed to allocate input buffer");
            return;
        }

        // Re-fetch heap pointer (malloc may have grown memory)
        heap = wasmtime_memory_data(ctx, &memory_);
        memcpy(heap + input_ptr, msg->data.data(), msg->data.size());

        // 2. Compute some_v = floor(origin[2] / resolution)
        int32_t some_v = (int32_t)std::floor(msg->origin[2] / msg->resolution);

        // 3. Call generate (export "e")
        wasmtime_val_t args[11];
        args[0]  = { .kind = WASMTIME_I32, .of = { .i32 = input_ptr } };
        args[1]  = { .kind = WASMTIME_I32, .of = { .i32 = (int32_t)msg->data.size() } };
        args[2]  = { .kind = WASMTIME_I32, .of = { .i32 = 80000 } };
        args[3]  = { .kind = WASMTIME_I32, .of = { .i32 = wasm_decompress_buf_ } };
        args[4]  = { .kind = WASMTIME_I32, .of = { .i32 = wasm_decompressed_size_ } };
        args[5]  = { .kind = WASMTIME_I32, .of = { .i32 = wasm_positions_buf_ } };
        args[6]  = { .kind = WASMTIME_I32, .of = { .i32 = wasm_uvs_buf_ } };
        args[7]  = { .kind = WASMTIME_I32, .of = { .i32 = wasm_indices_buf_ } };
        args[8]  = { .kind = WASMTIME_I32, .of = { .i32 = wasm_face_count_ } };
        args[9]  = { .kind = WASMTIME_I32, .of = { .i32 = wasm_point_count_ } };
        args[10] = { .kind = WASMTIME_I32, .of = { .i32 = some_v } };

        wasm_trap_t *trap = NULL;
        wasmtime_val_t gen_result;
        wasmtime_error_t *error = wasmtime_func_call(ctx, &func_generate_, args, 11, &gen_result, 1, &trap);
        if (error || trap) {
            if (error) wasmtime_error_delete(error);
            if (trap) wasm_trap_delete(trap);
            RCLCPP_WARN(this->get_logger(), "WASM generate() failed");
            // Free input
            wasmtime_val_t fp = { .kind = WASMTIME_I32, .of = { .i32 = input_ptr } };
            wasmtime_func_call(ctx, &func_free_, &fp, 1, NULL, 0, &trap);
            if (trap) wasm_trap_delete(trap);
            return;
        }

        // 4. Read counts from WASM heap
        heap = wasmtime_memory_data(ctx, &memory_);
        int32_t point_count, face_count_val, decompressed_size_val;
        memcpy(&point_count, heap + wasm_point_count_, sizeof(int32_t));
        memcpy(&face_count_val, heap + wasm_face_count_, sizeof(int32_t));
        memcpy(&decompressed_size_val, heap + wasm_decompressed_size_, sizeof(int32_t));

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "WASM output: point_count=%d, face_count=%d, decompressed_size=%d, input_size=%zu",
            point_count, face_count_val, decompressed_size_val, msg->data.size());

        // DEBUG: dump first 10 raw float values from positions and uvs
        if (face_count_val > 0) {
            const float *dbg_pos = reinterpret_cast<const float*>(heap + wasm_positions_buf_);
            const float *dbg_uvs = reinterpret_cast<const float*>(heap + wasm_uvs_buf_);
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "positions[0..8]: %.2f %.2f %.2f | %.2f %.2f %.2f | %.2f %.2f %.2f",
                dbg_pos[0], dbg_pos[1], dbg_pos[2],
                dbg_pos[3], dbg_pos[4], dbg_pos[5],
                dbg_pos[6], dbg_pos[7], dbg_pos[8]);
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "uvs[0..5]: %.4f %.4f | %.4f %.4f | %.4f %.4f",
                dbg_uvs[0], dbg_uvs[1], dbg_uvs[2], dbg_uvs[3], dbg_uvs[4], dbg_uvs[5]);
            // Also check raw bytes
            const uint8_t *raw_pos = heap + wasm_positions_buf_;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "raw pos bytes[0..11]: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
                raw_pos[0], raw_pos[1], raw_pos[2], raw_pos[3],
                raw_pos[4], raw_pos[5], raw_pos[6], raw_pos[7],
                raw_pos[8], raw_pos[9], raw_pos[10], raw_pos[11]);
            const uint8_t *raw_uvs = heap + wasm_uvs_buf_;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "raw uvs bytes[0..7]: %02x %02x %02x %02x %02x %02x %02x %02x",
                raw_uvs[0], raw_uvs[1], raw_uvs[2], raw_uvs[3],
                raw_uvs[4], raw_uvs[5], raw_uvs[6], raw_uvs[7]);
        }

        if (face_count_val <= 0) {
            // Free input and return
            wasm_trap_t *t = NULL;
            wasmtime_val_t fp = { .kind = WASMTIME_I32, .of = { .i32 = input_ptr } };
            wasmtime_func_call(ctx, &func_free_, &fp, 1, NULL, 0, &t);
            if (t) wasm_trap_delete(t);
            return;
        }

        // 5. Read positions and UVs as raw uint8 bytes (like Python does)
        // positions: face_count * 12 bytes, read as uint8, reshape to Nx3
        // uvs: face_count * 8 bytes, read as uint8, reshape to Nx2
        const uint8_t *pos_bytes = heap + wasm_positions_buf_;
        const uint8_t *uvs_bytes = heap + wasm_uvs_buf_;

        // Number of "points" = (face_count * 12) / 3 = face_count * 4
        // But Python does reshape(-1, 3) on the uint8 array of size face_count*12
        // So num_points = face_count * 12 / 3 = face_count * 4
        int32_t num_pos_bytes = face_count_val * 12;
        int32_t num_uvs_bytes = face_count_val * 8;
        int32_t num_points = num_pos_bytes / 3;  // each point = 3 uint8 values
        // UVs: num_uvs_bytes / 2 = face_count * 4 (same as num_points)

        float resolution = (float)msg->resolution;
        float ox = (float)msg->origin[0], oy = (float)msg->origin[1], oz = (float)msg->origin[2];

        // 6. Process: scale, offset, filter by intensity, deduplicate
        std::unordered_set<std::array<float, 4>, PointHash> unique_points;
        unique_points.reserve(num_points);

        for (int32_t i = 0; i < num_points; i++) {
            float x = (float)pos_bytes[i * 3 + 0] * resolution + ox;
            float y = (float)pos_bytes[i * 3 + 1] * resolution + oy;
            float z = (float)pos_bytes[i * 3 + 2] * resolution + oz;
            float uv0 = (float)uvs_bytes[i * 2 + 0];
            float uv1 = (float)uvs_bytes[i * 2 + 1];
            float intensity = std::min(uv0, uv1);

            if (intensity > 0.0f) {
                unique_points.insert({x, y, z, intensity});
            }
        }

        // 7. Build PointCloud2 message
        auto cloud_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
        cloud_msg->header.stamp = this->now();
        cloud_msg->header.frame_id = msg->frame_id;
        cloud_msg->height = 1;
        cloud_msg->width = (uint32_t)unique_points.size();
        cloud_msg->is_dense = true;
        cloud_msg->is_bigendian = false;

        // Define fields: x, y, z, intensity (FLOAT32 each)
        const uint32_t POINT_STEP = 16;
        cloud_msg->point_step = POINT_STEP;
        cloud_msg->row_step = POINT_STEP * cloud_msg->width;
        cloud_msg->data.resize(cloud_msg->row_step);

        sensor_msgs::msg::PointField field;
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        field.name = "x"; field.offset = 0;
        cloud_msg->fields.push_back(field);
        field.name = "y"; field.offset = 4;
        cloud_msg->fields.push_back(field);
        field.name = "z"; field.offset = 8;
        cloud_msg->fields.push_back(field);
        field.name = "intensity"; field.offset = 12;
        cloud_msg->fields.push_back(field);

        // Fill data
        uint8_t *out_ptr = cloud_msg->data.data();
        for (const auto &pt : unique_points) {
            memcpy(out_ptr + 0,  &pt[0], 4);
            memcpy(out_ptr + 4,  &pt[1], 4);
            memcpy(out_ptr + 8,  &pt[2], 4);
            memcpy(out_ptr + 12, &pt[3], 4);
            out_ptr += POINT_STEP;
        }

        // 7b. Sanity filter: intermittent WASM runtime bug produces absurd
        // positions (e.g. 1e9+). Sample up to 100 points; if any x/y is NaN,
        // inf, or |coord| > 1000m, drop the entire frame rather than feed
        // garbage to the scan matcher.
        {
            const float MAX_ABS_COORD = 1000.0f;
            const uint32_t SAMPLE_LIMIT = 100;
            const uint32_t to_check = std::min<uint32_t>(cloud_msg->width, SAMPLE_LIMIT);
            const uint8_t *check_ptr = cloud_msg->data.data();
            bool bad_frame = false;
            float bad_x = 0.0f, bad_y = 0.0f;
            uint32_t bad_idx = 0;
            for (uint32_t i = 0; i < to_check; i++) {
                float x, y;
                memcpy(&x, check_ptr + i * POINT_STEP + 0, 4);
                memcpy(&y, check_ptr + i * POINT_STEP + 4, 4);
                if (std::isnan(x) || std::isnan(y) || std::isinf(x) || std::isinf(y) ||
                    std::fabs(x) > MAX_ABS_COORD || std::fabs(y) > MAX_ABS_COORD) {
                    bad_frame = true;
                    bad_x = x; bad_y = y; bad_idx = i;
                    break;
                }
            }
            if (bad_frame) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Dropping frame: WASM produced absurd position idx=%u x=%g y=%g (width=%u)",
                    bad_idx, bad_x, bad_y, cloud_msg->width);
                wasm_trap_t *t = NULL;
                wasmtime_val_t fp = { .kind = WASMTIME_I32, .of = { .i32 = input_ptr } };
                wasmtime_func_call(ctx, &func_free_, &fp, 1, NULL, 0, &t);
                if (t) wasm_trap_delete(t);
                return;
            }
        }

        // 8. Publish
        pub_->publish(std::move(cloud_msg));

        // 9. Free input buffer
        {
            wasm_trap_t *t = NULL;
            wasmtime_val_t fp = { .kind = WASMTIME_I32, .of = { .i32 = input_ptr } };
            wasmtime_func_call(ctx, &func_free_, &fp, 1, NULL, 0, &t);
            if (t) wasm_trap_delete(t);
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Published PointCloud2: %zu unique points", unique_points.size());
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VoxelDecoderNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
