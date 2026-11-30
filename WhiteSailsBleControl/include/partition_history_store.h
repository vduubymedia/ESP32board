#pragma once
#include "cycle_journal.h"
#include <esp_partition.h>

namespace ws {
class PartitionHistoryStore : public HistoryStore {
 public:
  bool discover(uint32_t flashBytes) {
    partition_=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_SPIFFS,"spiffs");
    return partition_&&!partition_->encrypted&&partition_->address%4096==0&&partition_->size>=4096&&
      partition_->size%4096==0&&partition_->address<=flashBytes&&partition_->size<=flashBytes-partition_->address;
  }
  uint32_t size() const override {return partition_?partition_->size:0;}
  bool read(uint32_t offset,void* bytes,size_t count) override {
    return partition_&&offset<=size()&&count<=size()-offset&&esp_partition_read(partition_,offset,bytes,count)==ESP_OK;
  }
  bool write(uint32_t offset,const void* bytes,size_t count) override {
    return partition_&&offset<=size()&&count<=size()-offset&&esp_partition_write(partition_,offset,bytes,count)==ESP_OK;
  }
 private:
  const esp_partition_t* partition_=nullptr;
};
}
