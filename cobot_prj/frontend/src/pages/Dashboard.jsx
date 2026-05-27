import React, { useState, useEffect, useRef, useCallback } from 'react';

// --- [설정 및 상수] ---
const API_BASE_URL = import.meta.env.VITE_API_URL || "http://localhost:5000/api";

const STEPS = ['SEASONING', 'TENDERIZING', 'BATTER_WAIT', 'FRYING', 'SAUCING', 'DONE'];

const STEP_LABELS = {
  SEASONING: '시즈닝',
  TENDERIZING: '연육',
  BATTER_WAIT: '반죽대기',
  FRYING: '튀김',
  SAUCING: '소스',
  DONE: '완료'
};

const NEXT_STEP = {
  SEASONING: 'TENDERIZING',
  TENDERIZING: 'BATTER_WAIT',
  FRYING: 'SAUCING',
  SAUCING: 'DONE'
};

const STATE_LABELS = {
  IDLE: '대기',
  TASK_RUNNING: '작업 중',
  STOP_REQUESTED: '정지 요청됨',
  STOPPED: '정지됨',
  RECOVERY_RUNNING: '복구 중',
  RECOVERY_DONE: '복구 완료',
  READY_TO_RETRY: '재시작 대기',
  ERROR: '오류',
  UNKNOWN: '상태 미확인'
};

const STATE_BADGE_CLASS = {
  IDLE: 'bg-slate-700 text-slate-200',
  TASK_RUNNING: 'bg-blue-600 text-white',
  STOP_REQUESTED: 'bg-orange-600 text-white',
  STOPPED: 'bg-red-600 text-white',
  RECOVERY_RUNNING: 'bg-purple-600 text-white',
  RECOVERY_DONE: 'bg-green-700 text-white',
  READY_TO_RETRY: 'bg-green-600 text-white',
  ERROR: 'bg-red-700 text-white',
  UNKNOWN: 'bg-slate-700 text-slate-300'
};

const parseBool = (value) => {
  if (typeof value === 'boolean') return value;
  if (typeof value === 'string') return value.toLowerCase() === 'true';
  return false;
};

const normalizeSystemState = (data) => {
  if (!data) {
    return {
      state: 'UNKNOWN',
      current_task: null,
      stopped_task: null,
      robot_busy: false,
      last_error: '',
      message: ''
    };
  }

  return {
    state: data.state || 'UNKNOWN',
    current_task: data.current_task ?? null,
    stopped_task: data.stopped_task ?? null,
    robot_busy: parseBool(data.robot_busy),
    last_error: data.last_error || '',
    message: data.message || data.raw_message || ''
  };
};

const Dashboard = ({ user, onLogout, onShowHistory }) => {
  // ==========================================================
  // 상태 관리
  // ==========================================================

  const [jobId, setJobId] = useState(null);
  const [currentStep, setCurrentStep] = useState('SEASONING');
  const [logs, setLogs] = useState([]);
  const [isLoading, setIsLoading] = useState(true);
  const [initError, setInitError] = useState(null);

  // 공정 시작 버튼 중복 클릭 방지용
  // STOP 버튼은 이 값과 무관하게 눌릴 수 있어야 한다.
  const [isCommandSending, setIsCommandSending] = useState(false);

  const [systemState, setSystemState] = useState({
    state: 'UNKNOWN',
    current_task: null,
    stopped_task: null,
    robot_busy: false,
    last_error: '',
    message: ''
  });

  // ==========================================================
  // Refs
  // ==========================================================

  const jobIdRef = useRef(null);
  const currentTaskIdRef = useRef(null);

  const activeRobotTaskRef = useRef(null);
  const activeRobotTaskIdRef = useRef(null);

  const isInitialized = useRef(false);
  const completionHandledRef = useRef(false);
  const stopHandledRef = useRef(false);
  const hasSeenRunningRef = useRef(false);

  useEffect(() => {
    jobIdRef.current = jobId;
  }, [jobId]);

  // ==========================================================
  // 로그 기록
  // ==========================================================

  const addLog = useCallback((msg, type = 'INFO', taskId = null) => {
    const time = new Date().toLocaleTimeString();

    setLogs(prev => [{ time, msg, type }, ...prev].slice(0, 10));

    const tid = taskId ?? currentTaskIdRef.current;

    if (!tid) return;

    fetch(`${API_BASE_URL}/log`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        task_id: tid,
        log_level: type.toLowerCase(),
        message: msg
      }),
      credentials: 'include'
    }).catch(e => console.error('로그 전송 실패:', e));
  }, []);

  // ==========================================================
  // API 함수
  // ==========================================================

  const startRobotTask = useCallback(async (jid, taskName) => {
    if (!jid) return null;

    try {
      const res = await fetch(`${API_BASE_URL}/task/start`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          job_id: jid,
          task_name: taskName
        }),
        credentials: 'include'
      });

      const data = await res.json();

      if (!res.ok || data.status === 'fail' || data.status === 'error') {
        console.error('task/start failed:', data);
        return null;
      }

      return data.task_id;
    } catch (e) {
      console.error('태스크 시작 실패:', e);
      return null;
    }
  }, []);

  const endTask = useCallback(async (taskId, status = 'COMPLETED') => {
    if (!taskId) return;

    try {
      await fetch(`${API_BASE_URL}/task/end`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          task_id: taskId,
          status
        }),
        credentials: 'include'
      });
    } catch (e) {
      console.error('태스크 종료 실패:', e);
    }
  }, []);

  const endJob = useCallback(async (jid, status = 'COMPLETED') => {
    if (!jid) return;

    try {
      await fetch(`${API_BASE_URL}/job/end`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          job_id: jid,
          status
        }),
        credentials: 'include'
      });
    } catch (e) {
      console.error('Job 종료 실패:', e);
    }
  }, []);

  const fetchSystemState = useCallback(async () => {
    try {
      const res = await fetch(`${API_BASE_URL}/system/state`, {
        method: 'GET',
        credentials: 'include'
      });

      const data = await res.json();
      const normalized = normalizeSystemState(data);

      setSystemState(normalized);
      return normalized;
    } catch (e) {
      console.error('시스템 상태 조회 실패:', e);

      const fallback = {
        state: 'UNKNOWN',
        current_task: null,
        stopped_task: null,
        robot_busy: false,
        last_error: '',
        message: 'system state unavailable'
      };

      setSystemState(fallback);
      return fallback;
    }
  }, []);

  // ==========================================================
  // Job 초기화
  // ==========================================================

  const initJob = useCallback(async () => {
    setIsLoading(true);
    setInitError(null);

    try {
      const res = await fetch(`${API_BASE_URL}/job/start`, {
        method: 'POST',
        credentials: 'include'
      });

      if (!res.ok) {
        throw new Error(`job/start HTTP ${res.status}`);
      }

      const data = await res.json();

      if (data.status !== 'success') {
        throw new Error(data.message || 'job/start failed');
      }

      setJobId(data.job_id);
      jobIdRef.current = data.job_id;
      setCurrentStep('SEASONING');

      currentTaskIdRef.current = null;
      activeRobotTaskRef.current = null;
      activeRobotTaskIdRef.current = null;

      completionHandledRef.current = false;
      stopHandledRef.current = false;
      hasSeenRunningRef.current = false;

      addLog(`공정 시작 준비 완료 (Job ID: ${data.job_id})`, 'INFO');

      // system/state는 실패해도 Dashboard 초기화 실패로 만들지 않음
      await fetchSystemState();

    } catch (e) {
      console.error('초기화 실패:', e);
      setInitError('서버 연결 실패. 로그인 세션, app.py, /api/job/start 상태를 확인하세요.');
    } finally {
      setIsLoading(false);
    }
  }, [addLog, fetchSystemState]);

  useEffect(() => {
    if (!isInitialized.current) {
      initJob();
      isInitialized.current = true;
    }
  }, [initJob]);

  // ==========================================================
  // system/state polling
  // ==========================================================

  useEffect(() => {
    const timer = setInterval(() => {
      fetchSystemState();
    }, 1000);

    return () => clearInterval(timer);
  }, [fetchSystemState]);

  // ==========================================================
  // Controller 상태 기반 완료/정지 처리
  // ==========================================================

  useEffect(() => {
    const activeTask = activeRobotTaskRef.current;
    const activeTaskId = activeRobotTaskIdRef.current;

    if (!activeTask || !activeTaskId) return;

    const state = systemState.state;

    if (
      state === 'TASK_RUNNING' ||
      state === 'STOP_REQUESTED' ||
      systemState.current_task === activeTask
    ) {
      hasSeenRunningRef.current = true;
    }

    // STOP 완료 처리
    if (state === 'STOPPED' && !stopHandledRef.current) {
      stopHandledRef.current = true;
      completionHandledRef.current = true;

      endTask(activeTaskId, 'STOPPED');
      addLog(`🛑 ${STEP_LABELS[activeTask]} 공정이 정지되었습니다.`, 'ERROR', activeTaskId);

      activeRobotTaskRef.current = null;
      activeRobotTaskIdRef.current = null;
      currentTaskIdRef.current = null;
      hasSeenRunningRef.current = false;

      setIsCommandSending(false);
      return;
    }

    // ERROR 처리
    if (state === 'ERROR' && !stopHandledRef.current) {
      stopHandledRef.current = true;
      completionHandledRef.current = true;

      endTask(activeTaskId, 'ERROR');
      addLog(`🚨 ${STEP_LABELS[activeTask]} 공정 중 오류가 발생했습니다.`, 'ERROR', activeTaskId);

      activeRobotTaskRef.current = null;
      activeRobotTaskIdRef.current = null;
      currentTaskIdRef.current = null;
      hasSeenRunningRef.current = false;

      setIsCommandSending(false);
      return;
    }

    // 정상 완료 처리
    // controller가 작업 완료 후 IDLE로 돌아온다는 전제
    if (
      hasSeenRunningRef.current &&
      state === 'IDLE' &&
      !systemState.robot_busy &&
      systemState.current_task === null &&
      !completionHandledRef.current
    ) {
      completionHandledRef.current = true;

      const completeTask = async () => {
        try {
          await endTask(activeTaskId, 'COMPLETED');
          addLog(`✅ ${STEP_LABELS[activeTask]} 공정 정상 완료`, 'INFO', activeTaskId);

          activeRobotTaskRef.current = null;
          activeRobotTaskIdRef.current = null;
          currentTaskIdRef.current = null;
          hasSeenRunningRef.current = false;

          if (activeTask === 'TENDERIZING') {
            addLog('🥣 반죽 대기 단계로 전환되었습니다. 반죽 작업을 완료한 뒤 튀김을 시작하세요.', 'INFO');
            setCurrentStep('BATTER_WAIT');
          } else if (activeTask === 'SAUCING') {
            await endJob(jobIdRef.current, 'COMPLETED');
            addLog('🍗 전체 공정 완료', 'INFO');
            setCurrentStep('DONE');
          } else {
            setCurrentStep(NEXT_STEP[activeTask]);
          }
        } catch (e) {
          console.error('완료 처리 실패:', e);
          addLog(`🚨 ${STEP_LABELS[activeTask]} 완료 처리 실패`, 'ERROR', activeTaskId);
        } finally {
          setIsCommandSending(false);
        }
      };

      completeTask();
    }
  }, [systemState, endTask, endJob, addLog]);

  // ==========================================================
  // 버튼 활성화 조건
  // ==========================================================

  const canStartTask = (taskName) => {
    if (!jobIdRef.current) return false;
    if (isCommandSending) return false;

    if (['TASK_RUNNING', 'STOP_REQUESTED', 'RECOVERY_RUNNING'].includes(systemState.state)) {
      return false;
    }

    if (systemState.state === 'STOPPED' || systemState.state === 'ERROR') {
      return false;
    }

    if (systemState.state === 'READY_TO_RETRY') {
      return systemState.stopped_task === taskName;
    }

    if (taskName === 'FRYING') {
      return currentStep === 'BATTER_WAIT' || currentStep === 'FRYING';
    }

    return currentStep === taskName;
  };

  // ==========================================================
  // 사용자 동작 핸들러
  // ==========================================================

  const handleStartTask = async (taskName) => {
    if (!canStartTask(taskName)) return;

    setIsCommandSending(true);
    completionHandledRef.current = false;
    stopHandledRef.current = false;
    hasSeenRunningRef.current = false;

    const taskId = await startRobotTask(jobIdRef.current, taskName);

    if (!taskId) {
      addLog(`🚨 ${STEP_LABELS[taskName]} 시작 실패`, 'ERROR');
      setIsCommandSending(false);
      return;
    }

    currentTaskIdRef.current = taskId;
    activeRobotTaskRef.current = taskName;
    activeRobotTaskIdRef.current = taskId;

    addLog(`▶️ ${STEP_LABELS[taskName]} 공정 시작 요청 완료`, 'INFO', taskId);

    await fetchSystemState();

    // 주의:
    // 여기서 setIsCommandSending(false)를 하지 않는다.
    // 공정 시작 버튼 중복 클릭 방지를 위해 작업 완료/STOP/ERROR 때 false로 돌린다.
    // 단, STOP 버튼은 isCommandSending과 무관하게 눌릴 수 있게 수정되어 있다.
  };

  const handleStop = async () => {
    if (!['TASK_RUNNING', 'STOP_REQUESTED'].includes(systemState.state)) return;

    try {
      const res = await fetch(`${API_BASE_URL}/task/stop`, {
        method: 'POST',
        credentials: 'include'
      });

      const data = await res.json();

      if (!res.ok || data.status === 'fail' || data.status === 'error') {
        throw new Error(data.message || 'STOP failed');
      }

      addLog('🛑 STOP 요청 전송 완료', 'ERROR', activeRobotTaskIdRef.current);
      await fetchSystemState();
    } catch (e) {
      console.error('STOP 실패:', e);
      addLog(`🚨 STOP 요청 실패: ${e.message}`, 'ERROR', activeRobotTaskIdRef.current);
    }
  };

  const handleRecovery = async () => {
    if (!['STOPPED', 'ERROR', 'STOP_REQUESTED'].includes(systemState.state)) return;

    try {
      const res = await fetch(`${API_BASE_URL}/recovery/start`, {
        method: 'POST',
        credentials: 'include'
      });

      const data = await res.json();

      if (!res.ok || data.status === 'fail' || data.status === 'error') {
        throw new Error(data.message || 'Recovery failed');
      }

      addLog('🔄 RECOVERY 요청 전송 완료', 'INFO');
      await fetchSystemState();
    } catch (e) {
      console.error('Recovery 실패:', e);
      addLog(`🚨 RECOVERY 요청 실패: ${e.message}`, 'ERROR');
    }
  };

  const handleLogoutClick = async () => {
    try {
      await fetch(`${API_BASE_URL}/logout`, {
        method: 'POST',
        credentials: 'include'
      });
    } catch (e) {
      console.error('로그아웃 실패:', e);
    } finally {
      onLogout();
    }
  };

  const handleNewJob = async () => {
    setLogs([]);

    currentTaskIdRef.current = null;
    activeRobotTaskRef.current = null;
    activeRobotTaskIdRef.current = null;

    completionHandledRef.current = false;
    stopHandledRef.current = false;
    hasSeenRunningRef.current = false;

    isInitialized.current = false;

    await initJob();
  };

  const getStepIdx = (step) => STEPS.indexOf(step);

  const isStopEnabled = ['TASK_RUNNING', 'STOP_REQUESTED'].includes(systemState.state);
  const isRecoveryEnabled = ['STOPPED', 'ERROR', 'STOP_REQUESTED'].includes(systemState.state);

  const currentTaskLabel =
    systemState.current_task && STEP_LABELS[systemState.current_task]
      ? STEP_LABELS[systemState.current_task]
      : systemState.current_task || '-';

  const stoppedTaskLabel =
    systemState.stopped_task && STEP_LABELS[systemState.stopped_task]
      ? STEP_LABELS[systemState.stopped_task]
      : systemState.stopped_task || '-';

  // ==========================================================
  // 렌더링
  // ==========================================================

  if (isLoading) {
    return (
      <div className="flex items-center justify-center min-h-screen bg-slate-950">
        <div className="text-center">
          <div className="w-16 h-16 border-4 border-blue-500 border-t-transparent rounded-full animate-spin mx-auto mb-6"></div>
          <p className="text-slate-400 font-bold animate-pulse">로봇 시스템 초기화 중...</p>
        </div>
      </div>
    );
  }

  if (initError) {
    return (
      <div className="flex items-center justify-center min-h-screen bg-slate-950">
        <div className="text-center">
          <p className="text-red-400 text-5xl mb-6">⚠️</p>
          <p className="text-red-400 font-bold mb-6">{initError}</p>
          <button
            onClick={initJob}
            className="px-8 py-3 bg-blue-600 hover:bg-blue-500 text-white font-black rounded-2xl transition-all"
          >
            재시도
          </button>
        </div>
      </div>
    );
  }

  const renderTaskButton = (taskName, title, buttonText, activeText, colorClass) => {
    const disabled = !canStartTask(taskName);

    return (
      <div className="text-center animate-in zoom-in duration-500">
        <h2 className="text-3xl font-black mb-8 text-slate-200">{title}</h2>

        {systemState.state === 'READY_TO_RETRY' && systemState.stopped_task === taskName && (
          <p className="text-green-400 font-bold mb-5">
            복구 완료. 정지했던 {STEP_LABELS[taskName]} 공정을 다시 시작할 수 있습니다.
          </p>
        )}

        {systemState.state === 'STOP_REQUESTED' && (
          <p className="text-orange-400 font-bold mb-5">
            STOP 요청 처리 중입니다. 로봇 작업 노드가 정지 응답을 반환할 때까지 기다려주세요.
          </p>
        )}

        <button
          onClick={() => handleStartTask(taskName)}
          disabled={disabled}
          className={`py-6 px-12 rounded-3xl text-2xl font-black shadow-lg transition-all ${
            disabled
              ? 'bg-slate-700 text-slate-400 cursor-not-allowed'
              : `${colorClass} text-white`
          }`}
        >
          {activeRobotTaskRef.current === taskName ? activeText : buttonText}
        </button>
      </div>
    );
  };

  return (
    <div className="p-8 bg-slate-950 min-h-screen text-slate-100 font-sans">
      <div className="max-w-7xl mx-auto flex justify-between items-center mb-8 border-b border-slate-800 pb-6">
        <div>
          <h1 className="text-2xl font-black italic text-blue-500 tracking-tighter">
            ROBOT OPS CENTER
          </h1>
          <p className="text-slate-500 text-xs font-bold uppercase tracking-widest">
            Operator: {user}
          </p>
        </div>

        <div className="flex gap-4">
          <button
            onClick={onShowHistory}
            className="px-5 py-2 bg-slate-800 hover:bg-slate-700 text-slate-300 border border-slate-700 rounded-xl text-xs font-black transition-all uppercase"
          >
            History
          </button>
          <button
            onClick={handleLogoutClick}
            className="px-5 py-2 bg-slate-900 hover:bg-red-900/30 text-slate-400 hover:text-red-400 border border-slate-800 rounded-xl text-xs font-black transition-all uppercase"
          >
            Logout System
          </button>
        </div>
      </div>

      <div className="max-w-5xl mx-auto flex justify-between mb-16 relative">
        <div className="absolute top-5 left-0 w-full h-0.5 bg-slate-800 -z-10"></div>

        {STEPS.map((step, idx) => (
          <div key={step} className="flex flex-col items-center">
            <div
              className={`w-12 h-12 rounded-full border-4 flex items-center justify-center font-bold transition-all duration-500 ${
                idx < getStepIdx(currentStep)
                  ? 'border-green-500 bg-green-600'
                  : idx === getStepIdx(currentStep)
                    ? 'border-blue-500 bg-blue-600 shadow-[0_0_20px_rgba(37,99,235,0.4)]'
                    : 'border-slate-700 bg-slate-800 text-slate-500'
              }`}
            >
              {idx < getStepIdx(currentStep) ? '✓' : idx + 1}
            </div>

            <span
              className={`mt-3 text-sm font-black ${
                idx < getStepIdx(currentStep)
                  ? 'text-green-400'
                  : idx === getStepIdx(currentStep)
                    ? 'text-blue-400'
                    : 'text-slate-500'
              }`}
            >
              {STEP_LABELS[step]}
            </span>
          </div>
        ))}
      </div>

      <div className="max-w-7xl mx-auto grid grid-cols-1 lg:grid-cols-4 gap-8">
        <div className="lg:col-span-3">
          <div className="bg-slate-900 border border-slate-800 p-10 rounded-[2.5rem] shadow-2xl min-h-[500px] flex flex-col justify-center relative overflow-hidden">
            <div className="absolute top-0 right-0 p-6 text-slate-800 font-black text-8xl select-none opacity-10">
              M0609
            </div>

            <div className="absolute top-8 left-8 flex gap-3">
              <button
                onClick={handleStop}
                disabled={!isStopEnabled}
                className={`px-6 py-3 rounded-2xl text-sm font-black transition-all ${
                  !isStopEnabled
                    ? 'bg-slate-800 text-slate-600 cursor-not-allowed'
                    : 'bg-red-600 hover:bg-red-500 text-white shadow-lg shadow-red-900/30'
                }`}
              >
                🛑 STOP
              </button>

              <button
                onClick={handleRecovery}
                disabled={!isRecoveryEnabled}
                className={`px-6 py-3 rounded-2xl text-sm font-black transition-all ${
                  !isRecoveryEnabled
                    ? 'bg-slate-800 text-slate-600 cursor-not-allowed'
                    : 'bg-purple-600 hover:bg-purple-500 text-white shadow-lg shadow-purple-900/30'
                }`}
              >
                🔄 RECOVERY
              </button>
            </div>

            <div className="absolute top-8 right-8 text-right">
              <div
                className={`inline-block px-4 py-2 rounded-xl text-xs font-black ${
                  STATE_BADGE_CLASS[systemState.state] || STATE_BADGE_CLASS.UNKNOWN
                }`}
              >
                {STATE_LABELS[systemState.state] || systemState.state}
              </div>
              <p className="text-[10px] text-slate-500 mt-2 font-bold">
                current: {currentTaskLabel}
              </p>
              <p className="text-[10px] text-slate-500 mt-1 font-bold">
                stopped: {stoppedTaskLabel}
              </p>
            </div>

            {currentStep === 'SEASONING' &&
              renderTaskButton(
                'SEASONING',
                '고기를 올리고 시즈닝을 시작하세요',
                '시즈닝 공정 시작',
                '로봇 시즈닝 중...',
                'bg-blue-600 hover:bg-blue-500 shadow-blue-900/40'
              )}

            {currentStep === 'TENDERIZING' &&
              renderTaskButton(
                'TENDERIZING',
                '시즈닝 완료. 연육 작업을 진행합니다.',
                '연육 공정 시작',
                '로봇 연육 중...',
                'bg-blue-600 hover:bg-blue-500 shadow-blue-900/40'
              )}

            {currentStep === 'BATTER_WAIT' && (
              <div className="text-center animate-in zoom-in duration-500">
                <h2 className="text-3xl font-black mb-8 text-slate-200">
                  반죽 완료 후 튀김기로 이동해주세요
                </h2>
                <p className="text-slate-500 font-bold mb-8">
                  반죽 대기는 DB task로 저장하지 않고, 화면 단계로만 관리합니다.
                </p>

                {systemState.state === 'STOP_REQUESTED' && (
                  <p className="text-orange-400 font-bold mb-5">
                    STOP 요청 처리 중입니다. 로봇 작업 노드가 정지 응답을 반환할 때까지 기다려주세요.
                  </p>
                )}

                <button
                  onClick={() => handleStartTask('FRYING')}
                  disabled={!canStartTask('FRYING')}
                  className={`py-6 px-12 rounded-3xl text-2xl font-black shadow-lg transition-all ${
                    !canStartTask('FRYING')
                      ? 'bg-slate-700 text-slate-400 cursor-not-allowed'
                      : 'bg-orange-600 hover:bg-orange-500 text-white shadow-orange-900/40'
                  }`}
                >
                  {activeRobotTaskRef.current === 'FRYING' ? '로봇 튀김 중...' : '튀김 공정 시작'}
                </button>
              </div>
            )}

            {currentStep === 'SAUCING' &&
              renderTaskButton(
                'SAUCING',
                '튀김 완료. 소스를 도포하세요.',
                '소스 도포 시작',
                '로봇 소스 도포 중...',
                'bg-yellow-600 hover:bg-yellow-500 shadow-yellow-900/40'
              )}

            {currentStep === 'DONE' && (
              <div className="text-center animate-in zoom-in duration-500">
                <p className="text-8xl mb-6">🍗</p>
                <h2 className="text-4xl font-black text-green-400 mb-4">
                  공정 완료!
                </h2>
                <p className="text-slate-500 font-bold mb-10">
                  Job #{jobId} 정상 종료되었습니다.
                </p>
                <button
                  onClick={handleNewJob}
                  className="bg-green-600 hover:bg-green-500 text-white font-black py-5 px-12 rounded-3xl text-xl shadow-lg transition-all"
                >
                  새 공정 시작
                </button>
              </div>
            )}

            {['STOPPED', 'ERROR'].includes(systemState.state) && (
              <div className="absolute bottom-8 left-8 right-8 bg-red-950/40 border border-red-900/60 rounded-2xl p-4">
                <p className="text-red-300 text-sm font-bold">
                  로봇이 정지/오류 상태입니다. RECOVERY를 먼저 수행하세요.
                </p>
              </div>
            )}

            {systemState.state === 'READY_TO_RETRY' && (
              <div className="absolute bottom-8 left-8 right-8 bg-green-950/40 border border-green-900/60 rounded-2xl p-4">
                <p className="text-green-300 text-sm font-bold">
                  복구 완료. 정지했던 공정만 다시 시작할 수 있습니다.
                </p>
              </div>
            )}
          </div>
        </div>

        <div className="bg-slate-900 border border-slate-800 p-8 rounded-[2rem] shadow-xl flex flex-col h-full">
          <h3 className="text-lg font-black mb-6 text-slate-400 uppercase tracking-tighter flex items-center">
            <span className="mr-2">📋</span> Real-time Logs
          </h3>

          <div className="mb-6 p-4 bg-slate-950 border border-slate-800 rounded-2xl">
            <p className="text-[10px] text-slate-600 font-black uppercase mb-2">
              Controller State
            </p>
            <p className="text-sm text-slate-300 font-bold">
              상태: {STATE_LABELS[systemState.state] || systemState.state}
            </p>
            <p className="text-xs text-slate-500 mt-1">
              작업 중: {currentTaskLabel}
            </p>
            <p className="text-xs text-slate-500 mt-1">
              정지 공정: {stoppedTaskLabel}
            </p>
            {systemState.last_error && (
              <p className="text-xs text-red-400 mt-2">
                Error: {systemState.last_error}
              </p>
            )}
          </div>

          <div className="space-y-4 flex-grow overflow-hidden font-mono text-[13px]">
            {logs.length === 0 ? (
              <p className="text-slate-700 text-xs font-bold italic text-center pt-10">
                No logs yet...
              </p>
            ) : (
              logs.map((log, i) => (
                <div
                  key={i}
                  className="border-l-2 border-slate-800 pl-4 py-1 hover:bg-slate-800/30 transition-all"
                >
                  <div className="text-slate-600 text-[10px]">{log.time}</div>
                  <div
                    className={`text-sm ${
                      log.type === 'ERROR'
                        ? 'text-red-400'
                        : log.type === 'WARN'
                          ? 'text-orange-400'
                          : 'text-slate-300'
                    }`}
                  >
                    {log.msg}
                  </div>
                </div>
              ))
            )}
          </div>

          <div className="mt-6 pt-4 border-t border-slate-800 text-[10px] text-slate-600 font-bold uppercase">
            STATUS: {jobId ? `ONLINE · JOB #${jobId}` : 'OFFLINE'}
          </div>
        </div>
      </div>
    </div>
  );
};

export default Dashboard;