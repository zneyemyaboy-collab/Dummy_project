#ifndef DUMMY_STREAM_ENDPOINT_HPP
#define DUMMY_STREAM_ENDPOINT_HPP

#include "fibre/protocol.hpp"

// 原始字节端点：一次 USB 往返里同时收指令、回状态（普通 Fibre 函数每个参数都要单独往返）。
// 回包受 Fibre TX_BUF_SIZE 限制，最多 30 字节。JSON 里登记为 "type":"raw"。
template<typename TObj>
class RawEndpoint : public Endpoint
{
public:
    using Handler = size_t (TObj::*)(const uint8_t*, size_t, uint8_t*, size_t);
    static constexpr size_t endpoint_count = 1;
    static constexpr size_t kMaxResponse = TX_BUF_SIZE - 2;

    RawEndpoint(const char* name, TObj& obj, Handler handler) :
        name_(name), obj_(&obj), handler_(handler)
    {}

    void write_json(size_t id, StreamSink* output)
    {
        write_string("{\"name\":\"", output);
        write_string(name_, output);
        write_string("\",\"id\":", output);
        char id_buf[10];
        snprintf(id_buf, sizeof(id_buf), "%u", (unsigned) id);
        write_string(id_buf, output);
        write_string(",\"type\":\"raw\",\"access\":\"rw\"}", output);
    }

    Endpoint* get_by_name(const char* name, size_t length)
    {
        if (!strncmp(name, name_, length))
            return this;
        return nullptr;
    }

    void register_endpoints(Endpoint** list, size_t id, size_t length)
    {
        if (id < length)
            list[id] = this;
    }

    void handle(const uint8_t* input, size_t input_length, StreamSink* output) final
    {
        uint8_t buffer[kMaxResponse];
        size_t written = (obj_->*handler_)(input, input_length, buffer, sizeof(buffer));
        if (output && written)
            output->process_bytes(buffer, written, nullptr);
    }

private:
    const char* name_;
    TObj* obj_;
    Handler handler_;
};

template<typename TObj>
RawEndpoint<TObj> make_raw_endpoint(const char* name, TObj& obj,
                                    typename RawEndpoint<TObj>::Handler handler)
{
    return RawEndpoint<TObj>(name, obj, handler);
}

#endif // DUMMY_STREAM_ENDPOINT_HPP
