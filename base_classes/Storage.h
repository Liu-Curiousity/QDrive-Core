/**
 * @file        Storage.h
 * @brief 		a library for storage datas using embedded flash
 * @detail
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        26-11-26
 * @version 	V2.2.0
 * @note 		
 * @warning	    
 * @par 		history
                V1.0.0 on 25-4-22
                V2.0.0 on 25-12-23, add storage_size member variable
                V2.1.0 on 26-3-8, verify the uint8_t * to void *
                V2.2.0 on 26-11-26, extend interface
 * @copyright   (c) 2026 QDrive
 * */

#ifndef STORAGE_H
#define STORAGE_H

#include <cstddef>

class Storage {
public:
    struct WriteItem {
        uint32_t address;
        const void *data;
        std::size_t size;
    };

    explicit Storage(const std::size_t StorageSize) : storage_size(StorageSize) {}
    virtual ~Storage() = default;
    // user should define constructor self, just to assign the member variables. it should decouple from the hardware

    bool initialized = false;
    const std::size_t storage_size = 0; // storage size in bytes

    virtual void init() = 0;

    /**
     * @brief 向储存区写入count个字节
     * @param addr 储存区地址(类似于VMA)
     * @param buff 写入缓冲区
     * @param count 写入字节数
     * @return 操作是否成功
     */
    virtual bool write(uint32_t addr, void *buff, std::size_t count) = 0;

    /**
     * @brief 合并多个字段更新，同页数据一次写入；调用者保证源数据有效并串行访问
     * @param items 写入数据项
     * @param count 数据项数
     * @return 操作是否成功
     */
    virtual bool write_items(const WriteItem *items, std::size_t count) = 0;

    /**
     * @brief 从储存区读出count个字节
     * @param addr 储存区地址(类似于VMA)
     * @param buff 读出缓冲区
     * @param count 读取字节数
     * @return 操作是否成功
     */
    virtual bool read(uint32_t addr, void *buff, std::size_t count) = 0;
};

#endif //STORAGE_H
