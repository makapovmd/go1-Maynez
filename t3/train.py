"""Reward-driven population training on the supplied MuJoCo model."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from pathlib import Path
from statistics import mean
from time import perf_counter

import mujoco
import numpy as np

from policy import INITIAL, PARAMETER_MAX, PARAMETER_MIN, Policy
from simulate import WalkingSimulator


WORKER_SIMULATOR = None
WORKER_REWARD = None

REWARDS = {
    'progress': 'forward distance - 0.75*abs(lateral distance) - 2*mean(abs(roll)+abs(pitch)) '
                '- 2*mean(squared forward-speed error) - 1.5*fall - 0.012*guard_rejections',
    'tracking': 'min(forward distance, commanded distance) - 0.9*abs(distance error) '
                '- 0.75*abs(lateral distance) - 3*mean(abs(roll)+abs(pitch)) '
                '- 8*mean(squared forward-speed error) - 4*fall - 0.02*guard_rejections',
}


def setup_worker(model_dir, check_collision, reward_profile='progress'):
    global WORKER_SIMULATOR, WORKER_REWARD
    WORKER_SIMULATOR = WalkingSimulator(model_dir, check_collisions=check_collision)
    WORKER_REWARD = reward_profile


def evaluate_item(item):
    parameters, speed, seed, duration, randomized, judge_time = item
    result = WORKER_SIMULATOR.run(Policy(params=parameters), speed, seed, duration=duration,
                                 randomized=randomized, judge_time=judge_time)
    if WORKER_REWARD == 'tracking':
        wanted = speed * result['seconds']
        distance = result['distance']
        result['reward'] = (min(distance, wanted) - .9 * abs(distance - wanted) - .75 * abs(result['lateral'])
                            - 3 * result['tilted'] - 8 * result['tracking'] - 4 * result['fall']
                            - .02 * result['rejected'])
    return result


def dump(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n', encoding='utf-8')


def evaluate(pool, parameters, speed, seeds, duration, randomized=True, judge_time=False):
    return list(pool.map(evaluate_item, ((parameters, speed, seed, duration, randomized, judge_time) for seed in seeds)))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--model-dir', type=Path, default=Path('models/go1'))
    cli.add_argument('--output', type=Path, required=True)
    cli.add_argument('--seed', type=int, default=79113)
    cli.add_argument('--generations', type=int, default=12)
    cli.add_argument('--population', type=int, default=24)
    cli.add_argument('--workers', type=int, default=6)
    cli.add_argument('--duration', type=float, default=7.5)
    cli.add_argument('--speed', type=float, default=.42)
    cli.add_argument('--no-guard-during-training', action='store_true')
    cli.add_argument('--initial-weights', type=Path)
    cli.add_argument('--reward-profile', choices=tuple(REWARDS), default='progress')
    args = cli.parse_args()
    if args.population < 6 or args.population % 2:
        cli.error('Population must be even and at least 6')
    args.output.mkdir(parents=True, exist_ok=False)
    rng = np.random.default_rng(args.seed)
    margin = PARAMETER_MAX - PARAMETER_MIN
    initial = Policy(args.initial_weights).params if args.initial_weights else INITIAL.copy()
    center = np.clip((initial - PARAMETER_MIN) / margin, 0., 1.)
    config = {
        'algorithm': 'population evolution strategy with elitism and reward-ranked updates',
        'rng_seed': args.seed, 'generations': args.generations, 'population': args.population,
        'rollout_seconds_after_warmup': args.duration, 'warmup_seconds': 1.5,
        'command_speed_mps': args.speed, 'control_period_seconds': Policy.period,
        'mujoco': mujoco.__version__, 'numpy': np.__version__,
        'domain_randomization': {'ground_friction_scale': [.8, 1.2], 'mass_scale': [.96, 1.04],
                                 'initial_joint_noise_rad': .018, 'initial_root_velocity_noise': .08},
        'training_collision_guard': not args.no_guard_during_training, 'evaluation_collision_guard': True,
        'reward_profile': args.reward_profile, 'reward': REWARDS[args.reward_profile],
        'initial_weights_sha256': sha256(args.initial_weights.read_bytes()).hexdigest() if args.initial_weights else None,
        'model_xml_sha256': sha256((args.model_dir / 'go1.xml').read_bytes()).hexdigest(),
        'initial_parameters': initial.tolist(), 'kp': Policy.kp, 'kd': Policy.kd,
        'parameter_min': PARAMETER_MIN.tolist(), 'parameter_max': PARAMETER_MAX.tolist(),
    }
    dump(args.output / 'config.json', config)
    dump(args.output / 'initial_weights.json', {'parameters': initial.tolist()})
    best = center.copy()
    started = perf_counter()
    with ProcessPoolExecutor(max_workers=args.workers, initializer=setup_worker,
                             initargs=(args.model_dir, not args.no_guard_during_training, args.reward_profile)) as pool:
        with (args.output / 'training.jsonl').open('w', encoding='utf-8', buffering=1) as log:
            for iteration in range(args.generations):
                seed = int(rng.integers(1, 2**31))
                sigma = max(.06, .24 * .88**iteration)
                perturbations = rng.normal(size=((args.population - 2) // 2, center.size)) * sigma
                points = np.vstack((center, best, center + perturbations, center - perturbations)).clip(0., 1.)
                parameters = PARAMETER_MIN + points * margin
                results = list(pool.map(evaluate_item, (
                    (item, args.speed, seed, args.duration, True, False) for item in parameters
                )))
                order = np.argsort([-result['reward'] for result in results])
                elites = points[order[: max(3, args.population // 4)]]
                center = .30 * center + .70 * np.average(elites, weights=np.arange(len(elites), 0, -1), axis=0)
                best = points[order[0]].copy()
                best_result = results[order[0]]
                record = {'generation': iteration + 1, 'seed': seed, 'sigma': sigma,
                          'best': best_result, 'mean_reward': mean(r['reward'] for r in results),
                          'center': (PARAMETER_MIN + center * margin).tolist(),
                          'samples': [{'parameters': p.tolist(), **r} for p, r in zip(parameters, results)]}
                print(json.dumps({k: record[k] for k in ('generation', 'seed', 'best', 'mean_reward')}), flush=True)
                log.write(json.dumps(record) + '\n')
                dump(args.output / 'weights.json', {
                    'parameters': (PARAMETER_MIN + best * margin).tolist(), 'generation': iteration + 1,
                    'algorithm': config['algorithm'], 'seed': args.seed, 'speed_mps': args.speed,
                })
        candidates = [PARAMETER_MIN + best * margin, PARAMETER_MIN + center * margin]
        scores = []
        for item in candidates:
            metrics = evaluate(pool, item, args.speed, [65701, 65702, 65703], args.duration)
            scores.append(mean(r['reward'] for r in metrics))
        chosen = candidates[int(np.argmax(scores))]

    dump(args.output / 'weights.json', {'parameters': chosen.tolist(), 'algorithm': config['algorithm'],
                                       'generation': args.generations, 'seed': args.seed, 'speed_mps': args.speed})
    seeds = list(range(92011, 92021))
    with ProcessPoolExecutor(max_workers=args.workers, initializer=setup_worker,
                             initargs=(args.model_dir, True, args.reward_profile)) as pool:
        baseline = evaluate(pool, initial, args.speed, seeds, 25., judge_time=True)
        trained = evaluate(pool, chosen, args.speed, seeds, 90., judge_time=True)
        reference = evaluate(pool, chosen, args.speed, [0], 90., randomized=False, judge_time=True)
    for seed, before, after in zip(seeds, baseline, trained):
        print(f'holdout {seed}: {before["distance"]:.2f} m -> {after["distance"]:.2f} m, '
              f'{after["seconds"]:.2f} s, success={after["success"]}', flush=True)
    summary = {'heldout_seeds': seeds, 'baseline_max_seconds': 25., 'trained_max_seconds': 90.,
               'baseline': baseline, 'trained': trained, 'reference_model_no_randomization': reference[0],
               'baseline_successes': sum(item['success'] for item in baseline),
               'trained_successes': sum(item['success'] for item in trained),
               'elapsed_wall_seconds': perf_counter() - started}
    dump(args.output / 'results.json', summary)
    print(f'Holdout success: {summary["trained_successes"]}/10; unmodified model: {reference[0]}', flush=True)


if __name__ == '__main__':
    main()
