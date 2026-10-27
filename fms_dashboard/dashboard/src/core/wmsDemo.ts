// The demo task list of ~/ros2_fleet/scripts/tasks/wms_v2.py. The live dashboard reads it from the script itself through the
// control server (GET /api/wms/demo), so edits to the script show up; this copy is only the fallback for the
// simulator / when the control server is not reachable.
export interface WmsDemoTask {
  prefix: string;
  places: string[];
}

export const WMS_DEMO_FALLBACK: WmsDemoTask[] = [
  { prefix: 'task1', places: ['3'] },
  { prefix: 'task2', places: ['5'] },
  { prefix: 'task3', places: ['30'] },
  { prefix: 'task4', places: ['15'] },
  { prefix: 'task5', places: ['12'] },
  { prefix: 'task6', places: ['35'] },
  { prefix: 'task7', places: ['36'] },
  { prefix: 'task8', places: ['21'] },
  { prefix: 'task9', places: ['16'] },
  { prefix: 'task10', places: ['22'] },
  { prefix: 'task11', places: ['13'] },
  { prefix: 'task12', places: ['12'] },
  { prefix: 'task13', places: ['28'] },
  { prefix: 'task14', places: ['27'] },
  { prefix: 'task15', places: ['17'] },
  { prefix: 'task16', places: ['SLOWPOK'] },
  { prefix: 'task17', places: ['PIKACHU'] },
];
