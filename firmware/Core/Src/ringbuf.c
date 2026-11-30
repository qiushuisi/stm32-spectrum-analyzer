#include <stdint.h>
#include <stdbool.h>
#include "ringbuf.h"

/* ============================================================
 * 从空白重写：环形缓冲区
 *
 * 规则：
 *   1. 不许看 git log / 仓库旧版本 / 备份文件
 *   2. 不许让 AI 生成实现（可以问编译错误是什么意思）
 *   3. 可以查手册和标准库文档
 *   4. 写完要能编译 + 串口打印测试通过
 *
 * 要实现的 7 个函数（接口见 ringbuf.h）：
 *   ring_init      初始化：绑定存储区、清零 head/tail
 *   ring_put       写入 1 字节，成功 true / 满 false
 *   ring_get       读出 1 字节，成功 true / 空 false
 *   ring_count     当前存了多少字节
 *   ring_is_full   是否已满
 *   ring_peek      看前 n 个字节但不移动 tail（返回能否看够 n 个）
 *   ring_skip      跳过 n 个字节（移动 tail）
 *
 * 硬约束：
 *   - size 一定是 2 的幂，代码里不许出现 %
 *   - 容量 = size - 1（留一格区分空/满）
 *   - head/tail 已在 ringbuf.h 里标了 volatile，为什么？写进注释
 *   - 单生产者单消费者，不许关中断
 * ============================================================ */

/* 从这里开始写 */
//typedef struct {
//    uint8_t          *buf;     // 外部给的存储区
//    uint16_t          size;    // 必须是 2 的幂
//    volatile uint16_t head;    // 写指针，只有生产者改
//    volatile uint16_t tail;    // 读指针，只有消费者改
//} ringbuf_t;
//
//void     ring_init   (ringbuf_t *rb, uint8_t *storage, uint16_t size);
//bool     ring_put    (ringbuf_t *rb, uint8_t byte);
//bool     ring_get    (ringbuf_t *rb, uint8_t *byte);
//uint16_t ring_count  (ringbuf_t *rb);
//bool     ring_is_full(ringbuf_t *rb);
//bool	ring_peek(ringbuf_t *rb, uint8_t *out, uint16_t n);
//void	ring_skip(ringbuf_t *rb, uint16_t n);

void ring_init (ringbuf_t *rb, uint8_t *storage, uint16_t size)
{
	rb->size = size;
	rb->buf = storage;
	rb->head = 0;
	rb->tail = 0;
}

bool ring_is_full(ringbuf_t *rb)
{
	return ((rb->head+1)&(rb->size-1)) == rb->tail;
}

uint16_t ring_count  (ringbuf_t *rb)
{
	if(rb->head>rb->tail)	return(rb->head-rb->tail);
	else	return(rb->head+rb->size-rb->tail);
}

bool ring_put (ringbuf_t *rb, uint8_t byte)
{
	if(ring_is_full(rb))	return false;
	rb->buf[rb->head] = byte;
	rb->head = (rb->head+1)&(rb->size-1);//那head和tail撞上怎么办？数据put是写在head指的位置吗？
	return true;
}

bool ring_get (ringbuf_t *rb, uint8_t *byte)
{
	if(rb->tail== rb->head)	return false;//empty
	*byte = rb->buf[rb->tail];
	rb->tail = (rb->tail+1)&(rb->size-1);
	return true;
}

bool ring_peek(ringbuf_t *rb, uint8_t *out, uint16_t n)
{
	if(ring_count(rb) < n)	return false;
	else
	{
		uint16_t a = rb->tail;
		for(int i =0;i<n;i++)
		{
			*(out++) = rb->buf[(a++)&(rb->size-1)];
		}
		return true;
	}
}


bool ring_skip(ringbuf_t *rb, uint16_t n)
{
	if(n < ring_count(rb))
	{
		rb->tail = (rb->tail+n)&(rb->size-1);
		return true;
	}
	return false;
}

