#include "frame.h"

#include <cstdlib>

namespace esphome {
namespace video {

#ifndef USE_ESP32  // ESP32: frame_esp.cpp
void *large_alloc(size_t bytes) { return std::calloc(1, bytes); }
void large_free(void *p) { std::free(p); }
#endif

#ifndef USE_ESP32  // ESP32: frame_esp.cpp (newlib has no std::aligned_alloc)
BufferAllocator default_allocator() {
  BufferAllocator a;
  a.alloc = [](size_t size, size_t align) -> void * {
    if (align < sizeof(void *))
      align = sizeof(void *);
    const size_t rounded = (size + align - 1) / align * align;
    return std::aligned_alloc(align, rounded);
  };
  a.free = [](void *p) { std::free(p); };
  return a;
}
#endif

/* ---------------- FramePoolState ---------------- */
struct FramePoolState {
  BufferAllocator alloc;
  size_t size{0};
  bool ok{false};
  bool retired{false};
  std::vector<std::unique_ptr<FrameBuffer>> buffers;
  mutable std::mutex mutex;
  std::vector<FrameBuffer *> free;

  ~FramePoolState() {
    for (auto &b : this->buffers)
      if (b->data != nullptr)
        this->alloc.free(b->data);
  }

  void retire() {
    std::vector<uint8_t *> to_free;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      this->retired = true;
      to_free.reserve(this->free.size());
      for (FrameBuffer *b : this->free) {
        if (b->data != nullptr) {
          to_free.push_back(b->data);
          b->data = nullptr;
        }
      }
      this->free.clear();
    }
    for (uint8_t *p : to_free)
      this->alloc.free(p);
  }

  void release(FrameBuffer *b) {
    uint8_t *to_free = nullptr;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      if (this->retired) {
        to_free = b->data;
        b->data = nullptr;
      } else {
        this->free.push_back(b);
      }
    }
    if (to_free != nullptr)
      this->alloc.free(to_free);
  }
};

/* ---------------- FrameRef ---------------- */
FrameRef::FrameRef(FrameBuffer *b, std::shared_ptr<FramePoolState> pool)
    : b_(b), pool_(b != nullptr ? std::move(pool) : nullptr) {
  if (this->b_ != nullptr)
    this->b_->refs.fetch_add(1, std::memory_order_relaxed);
}
FrameRef::FrameRef(const FrameRef &o) : FrameRef(o.b_, o.pool_) {}
FrameRef::FrameRef(FrameRef &&o) noexcept : b_(o.b_), pool_(std::move(o.pool_)) { o.b_ = nullptr; }
FrameRef &FrameRef::operator=(const FrameRef &o) {
  if (this != &o) {
    FrameBuffer *b = o.b_;
    std::shared_ptr<FramePoolState> pool = o.pool_;
    if (b != nullptr)
      b->refs.fetch_add(1, std::memory_order_relaxed);
    this->reset();
    this->b_ = b;
    this->pool_ = b != nullptr ? std::move(pool) : nullptr;
  }
  return *this;
}
FrameRef &FrameRef::operator=(FrameRef &&o) noexcept {
  if (this != &o) {
    this->reset();
    this->b_ = o.b_;
    this->pool_ = std::move(o.pool_);
    o.b_ = nullptr;
  }
  return *this;
}
FrameRef::~FrameRef() { this->reset(); }
void FrameRef::reset() {
  FrameBuffer *b = this->b_;
  std::shared_ptr<FramePoolState> pool = std::move(this->pool_);
  this->b_ = nullptr;
  if (b != nullptr && b->refs.fetch_sub(1, std::memory_order_acq_rel) == 1)
    pool->release(b);
}

/* ---------------- FramePool ---------------- */
FramePool::FramePool(size_t count, size_t size, size_t align, BufferAllocator alloc)
    : state_(std::make_shared<FramePoolState>()) {
  this->state_->alloc = std::move(alloc);
  if (align == 0)
    align = 1;
  size = (size + align - 1) / align * align;
  this->state_->size = size;
  this->state_->ok = count > 0 && size > 0;
  for (size_t i = 0; i < count && this->state_->ok; i++) {
    auto b = std::make_unique<FrameBuffer>();
    b->data = static_cast<uint8_t *>(this->state_->alloc.alloc(size, align));
    b->capacity = size;
    if (b->data == nullptr) {
      this->state_->ok = false;
      break;
    }
    this->state_->free.push_back(b.get());
    this->state_->buffers.push_back(std::move(b));
  }
}

FramePool::~FramePool() {
  if (this->state_ != nullptr)
    this->state_->retire();
}

bool FramePool::ok() const { return this->state_ != nullptr && this->state_->ok; }

size_t FramePool::buffer_size() const { return this->state_ != nullptr ? this->state_->size : 0; }

FrameRef FramePool::acquire() {
  FrameBuffer *b = nullptr;
  {
    std::lock_guard<std::mutex> lock(this->state_->mutex);
    if (!this->state_->ok || this->state_->free.empty())
      return FrameRef();
    b = this->state_->free.back();
    this->state_->free.pop_back();
  }
  return FrameRef(b, this->state_);
}

size_t FramePool::free_count() const {
  std::lock_guard<std::mutex> lock(this->state_->mutex);
  return this->state_->free.size();
}

}  // namespace video
}  // namespace esphome
