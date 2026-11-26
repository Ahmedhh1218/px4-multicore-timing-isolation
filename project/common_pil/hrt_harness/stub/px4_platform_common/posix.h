#pragma once
#include <semaphore.h>
#include <time.h>
typedef sem_t px4_sem_t;
#define px4_sem_init sem_init
#define px4_sem_wait sem_wait
#define px4_sem_post sem_post
#define px4_sem_trywait sem_trywait
