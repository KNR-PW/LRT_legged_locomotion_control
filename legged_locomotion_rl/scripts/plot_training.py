#!/usr/bin/env python3

# Copyright (c) 2026, Bartłomiej Krajewski
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.

# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

# Authors: Bartłomiej Krajewski (https://github.com/BartlomiejK2)

"""
Plots of a training of train_sac from the CSV files of its directory (episodes.csv, evaluations.csv, training.csv),
saved in <training directory>/plots:
 - reward: reward of training episodes (moving mean and 10-90 % band) and of evaluations (mean and standard
   deviation),
 - episode_length: decisions of the episodes (the time limit is the episode step limit of parameters.txt),
 - terminations: shares of the termination reasons of training episodes (numbers in the reasons are replaced by
   N, the text after ':' is dropped),
 - reward_terms: mean per decision of every reward term (one panel per term),
 - velocity_error: mean base velocity errors (linear and angular),
 - mpc_divergences: diverged MPC solutions per 100 decisions,
 - sac: entropy coefficient and critic loss of SAC,
 - start_places: mean decisions and termination share per start place in the last part of the training.
Training values are moving means over episodes (--window), the x axis is the training loop step (one decision of
every environment). Needs numpy and matplotlib.

Usage: plot_training.py <training directory> [--window N] [--last-part F] [--format png|pdf|svg] [--show]
"""

import argparse
import csv
import math
import os
import re
import sys
from collections import Counter, OrderedDict

import numpy as np

# Categorical slots in their fixed order, inks and chrome (light surface)
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK = "#191919"
SECONDARY_INK = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
SURFACE = "#ffffff"

STEP_LABEL = "training step (one decision of every environment)"


def read_csv(path):
    """Rows of a CSV file as dictionaries, an empty list if the file is missing"""
    if not os.path.isfile(path):
        return []
    with open(path, newline="") as file:
        return list(csv.DictReader(file))


def column(rows, name):
    return np.array([float(row[name]) for row in rows], dtype=float)


def read_parameters(directory):
    parameters = {}
    path = os.path.join(directory, "parameters.txt")
    if os.path.isfile(path):
        with open(path) as file:
            for line in file:
                parts = line.split()
                if len(parts) == 2:
                    parameters[parts[0]] = parts[1]
    return parameters


def moving(values, window):
    """Moving mean, 10 % and 90 % quantiles over the last window values (fewer at the start)"""
    means, lows, highs = [], [], []
    for i in range(len(values)):
        part = values[max(0, i + 1 - window):i + 1]
        part = part[np.isfinite(part)]
        if len(part) == 0:
            means.append(math.nan)
            lows.append(math.nan)
            highs.append(math.nan)
        else:
            means.append(np.mean(part))
            lows.append(np.quantile(part, 0.1))
            highs.append(np.quantile(part, 0.9))
    return np.array(means), np.array(lows), np.array(highs)


def moving_ratio(numerators, denominators, window):
    """Moving ratio of sums over the last window values"""
    ratios = []
    for i in range(len(numerators)):
        start = max(0, i + 1 - window)
        denominator = np.sum(denominators[start:i + 1])
        ratios.append(np.sum(numerators[start:i + 1]) / denominator if denominator > 0 else math.nan)
    return np.array(ratios)


def group_evaluations(rows, name):
    """Steps of evaluations with the mean and the standard deviation of a column"""
    groups = OrderedDict()
    for row in rows:
        groups.setdefault(int(float(row["step"])), []).append(float(row[name]))
    steps = np.array(list(groups.keys()), dtype=float)
    means = np.array([np.mean(values) for values in groups.values()])
    deviations = np.array([np.std(values) for values in groups.values()])
    return steps, means, deviations


def thousands(value, _):
    """Tick label of a step: 20k instead of 20000"""
    return "%gk" % (value / 1000.0) if abs(value) >= 1000 else "%g" % value


def reason_category(reason):
    """Termination reason without numbers and details (text after ':')"""
    if not reason:
        return "time limit"
    return re.sub(r"\d+(\.\d+)?", "N", reason.split(":")[0]).strip()


def style(matplotlib):
    matplotlib.rcParams.update({
        "figure.facecolor": SURFACE,
        "axes.facecolor": SURFACE,
        "axes.edgecolor": AXIS,
        "axes.labelcolor": SECONDARY_INK,
        "axes.titlecolor": INK,
        "axes.titlesize": 11,
        "axes.labelsize": 9,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "axes.axisbelow": True,
        "grid.color": GRID,
        "grid.linestyle": "-",
        "grid.linewidth": 0.6,
        "xtick.color": SECONDARY_INK,
        "ytick.color": SECONDARY_INK,
        "xtick.labelsize": 8,
        "ytick.labelsize": 8,
        "legend.fontsize": 8,
        "legend.frameon": False,
        "legend.labelcolor": INK,
        "text.color": INK,
        "lines.linewidth": 1.2,
        "font.family": "sans-serif",
    })


class Plotter:
    def __init__(self, directory, window, last_part, extension, show):
        import matplotlib
        if not show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as pyplot
        import matplotlib.ticker as ticker
        style(matplotlib)
        self.pyplot = pyplot
        self.ticker = ticker
        self.directory = directory
        self.window = window
        self.last_part = last_part
        self.extension = extension
        self.show = show
        self.plots_directory = os.path.join(directory, "plots")
        os.makedirs(self.plots_directory, exist_ok=True)

        self.episodes = read_csv(os.path.join(directory, "episodes.csv"))
        self.evaluations = read_csv(os.path.join(directory, "evaluations.csv"))
        self.training = read_csv(os.path.join(directory, "training.csv"))
        self.parameters = read_parameters(directory)
        self.saved = []

        if self.episodes:
            self.steps = column(self.episodes, "step")
            self.decisions = column(self.episodes, "decisions")
            self.term_names = [name[len("reward_"):] for name in self.episodes[0].keys()
                               if name.startswith("reward_")]

    def save(self, figure, name):
        figure.tight_layout()
        path = os.path.join(self.plots_directory, name + "." + self.extension)
        figure.savefig(path, dpi=150)
        self.saved.append(path)
        if not self.show:
            self.pyplot.close(figure)

    def training_line(self, axis, values, label="training", color=SERIES[0], band=True):
        means, lows, highs = moving(values, self.window)
        if band:
            axis.fill_between(self.steps, lows, highs, color=color, alpha=0.15, linewidth=0,
                              label="training 10-90 %")
        axis.plot(self.steps, means, color=color, label=label + " (mean of %d episodes)" % self.window)

    def evaluation_points(self, axis, name, color=SERIES[1]):
        if not self.evaluations:
            return
        steps, means, deviations = group_evaluations(self.evaluations, name)
        axis.errorbar(steps, means, yerr=deviations, color=color, marker="o", markersize=4, linewidth=1.2,
                      capsize=2, label="evaluation (mean and standard deviation)")

    def plot_reward(self):
        figure, axis = self.pyplot.subplots(figsize=(8, 4.5))
        self.training_line(axis, column(self.episodes, "reward"))
        self.evaluation_points(axis, "reward")
        axis.set_title("Reward of episodes")
        axis.set_xlabel(STEP_LABEL)
        axis.set_ylabel("sum of rewards of an episode")
        axis.legend()
        self.save(figure, "reward")

    def plot_episode_length(self):
        figure, axis = self.pyplot.subplots(figsize=(8, 4.5))
        self.training_line(axis, self.decisions)
        self.evaluation_points(axis, "decisions")
        if "episode_step_limit" in self.parameters:
            limit = float(self.parameters["episode_step_limit"])
            axis.axhline(limit, color=AXIS, linewidth=0.8)
            axis.annotate("time limit", (axis.get_xlim()[0], limit), xytext=(4, -10), textcoords="offset points",
                          color=SECONDARY_INK, fontsize=8)
        axis.set_title("Length of episodes")
        axis.set_xlabel(STEP_LABEL)
        axis.set_ylabel("decisions of an episode")
        axis.set_ylim(bottom=0)
        axis.legend(loc="lower right")
        self.save(figure, "episode_length")

    def plot_terminations(self):
        categories = [reason_category(row["termination_reason"]) if row["terminated"] == "1" else "time limit"
                      for row in self.episodes]
        counts = Counter(category for category in categories if category != "time limit")
        # At most 7 reasons with their own color, the others are one category
        top = [category for category, _ in counts.most_common(7)]
        if len(counts) > 7:
            top = top[:6]
        figure, axis = self.pyplot.subplots(figsize=(8, 4.5))
        names = top + (["other reasons"] if len(counts) > len(top) else [])
        for i, name in enumerate(names):
            if name == "other reasons":
                indicator = np.array([1.0 if c not in top and c != "time limit" else 0.0 for c in categories])
            else:
                indicator = np.array([1.0 if c == name else 0.0 for c in categories])
            share, _, _ = moving(indicator, self.window)
            axis.plot(self.steps, 100.0 * share, color=SERIES[i], label=name)
        # Sum of the reasons (only with more than one reason, otherwise it hides the reason)
        if len(names) > 1:
            terminated = np.array([0.0 if c == "time limit" else 1.0 for c in categories])
            share, _, _ = moving(terminated, self.window)
            axis.plot(self.steps, 100.0 * share, color=SECONDARY_INK, linewidth=0.8, label="all terminations")
        axis.set_title("Terminations of training episodes (share of the last %d episodes)" % self.window)
        axis.set_xlabel(STEP_LABEL)
        axis.set_ylabel("episodes [%]")
        axis.set_ylim(0, 100)
        axis.legend(loc="upper right")
        self.save(figure, "terminations")

    def plot_reward_terms(self):
        number = len(self.term_names)
        columns = 4 if number > 4 else number
        rows = int(math.ceil(number / columns))
        figure, axes = self.pyplot.subplots(rows, columns, figsize=(3.0 * columns, 2.6 * rows), squeeze=False)
        for i, name in enumerate(self.term_names):
            axis = axes[i // columns][i % columns]
            per_decision = column(self.episodes, "reward_" + name) / np.maximum(self.decisions, 1.0)
            means, _, _ = moving(per_decision, self.window)
            axis.plot(self.steps, means, color=SERIES[0])
            axis.set_title(name.replace("_", " "), fontsize=9)
            axis.tick_params(labelsize=7)
            axis.xaxis.set_major_formatter(self.ticker.FuncFormatter(thousands))
        for i in range(number, rows * columns):
            axes[i // columns][i % columns].set_visible(False)
        figure.suptitle("Reward terms: mean per decision of training episodes (mean of %d episodes)" % self.window,
                        fontsize=11, color=INK)
        figure.supxlabel(STEP_LABEL, fontsize=9, color=SECONDARY_INK)
        self.save(figure, "reward_terms")

    def plot_velocity_error(self):
        figure, axes = self.pyplot.subplots(1, 2, figsize=(10, 4))
        for axis, name, unit in [(axes[0], "linear_velocity_error", "[m/s]"),
                                 (axes[1], "angular_velocity_error", "[rad/s]")]:
            self.training_line(axis, column(self.episodes, name), band=False)
            self.evaluation_points(axis, name)
            axis.set_title(name.replace("_", " ").capitalize(), fontsize=10)
            axis.set_xlabel(STEP_LABEL)
            axis.set_ylabel("mean of the episode " + unit)
            axis.set_ylim(bottom=0)
        axes[0].legend()
        figure.suptitle("Base velocity tracking (norm of commanded - measured)", fontsize=11, color=INK)
        self.save(figure, "velocity_error")

    def plot_mpc_divergences(self):
        figure, axis = self.pyplot.subplots(figsize=(8, 4.5))
        ratio = moving_ratio(column(self.episodes, "mpc_divergences"), self.decisions, self.window)
        axis.plot(self.steps, 100.0 * ratio, color=SERIES[0],
                  label="training (last %d episodes)" % self.window)
        if self.evaluations:
            steps, divergences, _ = group_evaluations(self.evaluations, "mpc_divergences")
            _, decisions, _ = group_evaluations(self.evaluations, "decisions")
            axis.plot(steps, 100.0 * divergences / np.maximum(decisions, 1.0), color=SERIES[1], marker="o",
                      markersize=4, label="evaluation")
        axis.set_title("Diverged MPC solutions")
        axis.set_xlabel(STEP_LABEL)
        axis.set_ylabel("per 100 decisions")
        axis.set_ylim(bottom=0)
        axis.legend()
        self.save(figure, "mpc_divergences")

    def plot_sac(self):
        steps = column(self.training, "step")
        figure, axes = self.pyplot.subplots(1, 2, figsize=(10, 4))
        for axis, name, title in [(axes[0], "entropy_coefficient", "Entropy coefficient (alpha)"),
                                  (axes[1], "critic_loss", "Critic loss")]:
            values = column(self.training, name)
            finite = np.isfinite(values) & (values > 0)
            if np.any(finite):
                axis.plot(steps[finite], values[finite], color=SERIES[0], marker="o" if np.sum(finite) < 30 else None,
                          markersize=3)
                axis.set_yscale("log")
                # Labels 1, 2, 5 of every decade (a log axis over less than a decade has no labels otherwise)
                axis.yaxis.set_major_locator(self.ticker.LogLocator(subs=(1.0, 2.0, 5.0)))
                axis.yaxis.set_major_formatter(self.ticker.FuncFormatter(lambda value, _: "%g" % value))
                axis.yaxis.set_minor_formatter(self.ticker.NullFormatter())
            else:
                axis.text(0.5, 0.5, "not computed yet", transform=axis.transAxes, ha="center",
                          color=SECONDARY_INK)
            axis.set_title(title, fontsize=10)
            axis.set_xlabel(STEP_LABEL)
        figure.suptitle("SAC", fontsize=11, color=INK)
        self.save(figure, "sac")

    def plot_start_places(self):
        first_step = self.steps.max() * (1.0 - self.last_part)
        recent = [row for row in self.episodes if float(row["step"]) >= first_step]
        places = sorted(set(row["start_place"] for row in recent))
        if not places:
            return
        lengths = [np.mean([float(row["decisions"]) for row in recent if row["start_place"] == place])
                   for place in places]
        terminations = [100.0 * np.mean([1.0 if row["terminated"] == "1" else 0.0 for row in recent
                                         if row["start_place"] == place]) for place in places]
        counts = [sum(1 for row in recent if row["start_place"] == place) for place in places]
        height = max(3.0, 0.32 * len(places) + 1.2)
        figure, axes = self.pyplot.subplots(1, 2, figsize=(10, height), sharey=True)
        positions = np.arange(len(places))
        for axis, values, title, unit in [(axes[0], lengths, "Mean decisions of an episode", "decisions"),
                                          (axes[1], terminations, "Terminated episodes", "[%]")]:
            axis.barh(positions, values, height=0.5, color=SERIES[0])
            axis.set_title(title, fontsize=10)
            axis.set_xlabel(unit)
            axis.grid(axis="y", visible=False)
        axes[0].set_yticks(positions)
        axes[0].set_yticklabels(["%s (%d)" % (place, count) for place, count in zip(places, counts)])
        axes[0].invert_yaxis()
        axes[1].set_xlim(0, 100)
        figure.suptitle("Start places, training episodes of the last %.0f %% of steps (number of episodes)"
                        % (100.0 * self.last_part), fontsize=11, color=INK)
        self.save(figure, "start_places")

    def summary(self):
        lines = []
        if self.episodes:
            terminated = sum(1 for row in self.episodes if row["terminated"] == "1")
            lines.append("training episodes: %d, terminated: %d (%.1f %%), last step: %d"
                         % (len(self.episodes), terminated, 100.0 * terminated / len(self.episodes),
                            int(self.steps.max())))
        if self.evaluations:
            steps, means, _ = group_evaluations(self.evaluations, "reward")
            best = int(np.argmax(means))
            lines.append("evaluations: %d, last: mean reward %.4g at step %d, best: %.4g at step %d"
                         % (len(steps), means[-1], steps[-1], means[best], steps[best]))
        return lines

    def run(self):
        if not self.episodes:
            print("No ended training episodes in %s yet" % self.directory)
        else:
            self.plot_reward()
            self.plot_episode_length()
            self.plot_terminations()
            self.plot_reward_terms()
            self.plot_velocity_error()
            self.plot_mpc_divergences()
            self.plot_start_places()
        if self.training:
            self.plot_sac()
        for line in self.summary():
            print(line)
        for path in self.saved:
            print("saved " + path)
        if self.show:
            self.pyplot.show()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("directory", help="training directory of train_sac")
    parser.add_argument("--window", type=int, default=50, help="episodes of the moving means (default 50)")
    parser.add_argument("--last-part", type=float, default=0.2,
                        help="part of the training steps for the start place plot (default 0.2: last 20 %%)")
    parser.add_argument("--format", default="png", choices=["png", "pdf", "svg"],
                        help="file format of the plots (pdf or svg for documents)")
    parser.add_argument("--show", action="store_true", help="show the plots in windows")
    arguments = parser.parse_args()
    if not os.path.isdir(arguments.directory):
        parser.error("%s is not a directory" % arguments.directory)
    if arguments.window < 1:
        parser.error("window has to be positive")
    if not 0.0 < arguments.last_part <= 1.0:
        parser.error("last part has to be in (0, 1]")
    Plotter(arguments.directory, arguments.window, arguments.last_part, arguments.format, arguments.show).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
