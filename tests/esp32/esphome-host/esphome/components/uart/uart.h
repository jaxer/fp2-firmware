#pragma once
#include "esphome/core/component.h"
#include <vector>
#include <deque>
#include <cstddef>
namespace esphome::uart {
struct UARTComponent { std::deque<uint8_t> rx; std::vector<uint8_t> tx; };
class UARTDevice { public:
 void set_uart_parent(UARTComponent *parent) { parent_=parent; }
 size_t available() const { return parent_->rx.size(); }
 bool read_byte(uint8_t *v) { if(parent_->rx.empty())return false; *v=parent_->rx.front();parent_->rx.pop_front();return true; }
 void write_array(const uint8_t *p,size_t n) { parent_->tx.insert(parent_->tx.end(),p,p+n); }
 void write_byte(uint8_t v) { parent_->tx.push_back(v); }
 void flush() {}
 private: UARTComponent *parent_=nullptr;
}; }
