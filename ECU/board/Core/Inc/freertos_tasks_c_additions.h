/* freertos_tasks_c_additions.h - the end of FreeRTOS tasks.c, which alone can see its
 * lists. Only with ECU_CRASH_DUMP. Author: Mahad Faisal* (2026) */
#include "freertos_crash_places.h"

#define CRASH_TASKS_MAX 20u

static BaseType_t prvCrashInRam( uint32_t ulAddress, uint32_t ulSize )
{
	return ( ( ulAddress & 3u ) == 0u ) && ( ulAddress >= 0x20000000u ) &&
		   ( ulAddress < 0x20080000u ) && ( ulSize <= ( 0x20080000u - ulAddress ) );
}

static uint32_t prvCrashTasks( const List_t *pxList, const TCB_t **ppxTasks, uint32_t ulCount )
{
	const ListItem_t *pxItem = ( const ListItem_t * ) &( pxList->xListEnd );
	for( uint32_t i = 0u; ( i < CRASH_TASKS_MAX ) && ( ulCount < CRASH_TASKS_MAX ); i++ )
	{
		pxItem = pxItem->pxNext;
		if( ( pxItem == ( const ListItem_t * ) &( pxList->xListEnd ) ) ||
			( prvCrashInRam( ( uint32_t ) pxItem, sizeof( *pxItem ) ) == pdFALSE ) ) break;
		const TCB_t *pxTask = ( const TCB_t * ) pxItem->pvOwner;
		if( prvCrashInRam( ( uint32_t ) pxTask, sizeof( *pxTask ) ) == pdFALSE ) break;
		if( pxTask != pxCurrentTCB ) ppxTasks[ ulCount++ ] = pxTask;
	}
	return ulCount;
}

uint32_t freertos_crash_places( crash_place_t *pxOut, uint32_t ulMax )
{
	static const TCB_t *pxTasks[ CRASH_TASKS_MAX ];
	uint32_t ulCount = 0u, ulTasks = 0u;
#define CRASH_PLACE( where, bytes ) \
	do { if( ulCount < ulMax ) pxOut[ ulCount++ ] = \
		( crash_place_t ) { ( uint32_t ) ( where ), ( uint32_t ) ( bytes ) }; } while( 0 )
#define CRASH_VARIABLE( name ) CRASH_PLACE( &( name ), sizeof( name ) )

	const TCB_t *const pxNow = pxCurrentTCB;
	if( prvCrashInRam( ( uint32_t ) pxNow, sizeof( *pxNow ) ) != pdFALSE )
	{
		CRASH_PLACE( pxNow, sizeof( *pxNow ) );
		if( ( prvCrashInRam( ( uint32_t ) pxNow->pxStack, 0u ) != pdFALSE ) &&
			( pxNow->pxEndOfStack > pxNow->pxStack ) )
		{
			CRASH_PLACE( pxNow->pxStack, ( uint32_t ) pxNow->pxEndOfStack + 8u - ( uint32_t ) pxNow->pxStack );
		}
	}
	CRASH_VARIABLE( pxCurrentTCB );
	CRASH_VARIABLE( pxReadyTasksLists );
	CRASH_VARIABLE( xDelayedTaskList1 );
	CRASH_VARIABLE( xDelayedTaskList2 );
	CRASH_VARIABLE( pxDelayedTaskList );
	CRASH_VARIABLE( pxOverflowDelayedTaskList );
	CRASH_VARIABLE( xPendingReadyList );
	CRASH_VARIABLE( xTasksWaitingTermination );
	CRASH_VARIABLE( xSuspendedTaskList );
	CRASH_VARIABLE( uxCurrentNumberOfTasks );
	CRASH_VARIABLE( xTickCount );
	CRASH_VARIABLE( xSchedulerRunning );
	if( xSchedulerRunning == pdFALSE ) return ulCount; /* the lists are not set up yet */

	for( UBaseType_t x = 0u; x < ( UBaseType_t ) configMAX_PRIORITIES; x++ )
	{
		ulTasks = prvCrashTasks( &( pxReadyTasksLists[ x ] ), pxTasks, ulTasks );
	}
	ulTasks = prvCrashTasks( &xDelayedTaskList1, pxTasks, ulTasks );
	ulTasks = prvCrashTasks( &xDelayedTaskList2, pxTasks, ulTasks );
	ulTasks = prvCrashTasks( &xSuspendedTaskList, pxTasks, ulTasks );
	for( uint32_t i = 0u; i < ulTasks; i++ ) CRASH_PLACE( pxTasks[ i ], sizeof( TCB_t ) );
	for( uint32_t i = 0u; i < ulTasks; i++ )
	{
		const uint32_t ulTop = ( uint32_t ) pxTasks[ i ]->pxTopOfStack;
		const uint32_t ulEnd = ( uint32_t ) pxTasks[ i ]->pxEndOfStack + 8u;
		if( ( ulEnd > ulTop ) && ( prvCrashInRam( ulTop, ulEnd - ulTop ) != pdFALSE ) )
		{
			CRASH_PLACE( ulTop, ulEnd - ulTop );
		}
	}
	return ulCount;
}
