# Git and GitHub Collaboration Guide

**Author:** Anjan P Manoj  
**Purpose:** Documentation-only Git workflow practice

## 1. Introduction

Git is a version control system that helps developers manage changes to files and maintain a history of their work. GitHub provides a platform for hosting Git repositories and collaborating with other developers.

This exercise focuses on understanding a basic contribution workflow without changing the existing project functionality.

## 2. Working with a Fork

A fork is a separate copy of a repository under a user's GitHub account. It allows contributors to work independently without directly modifying the original repository.

A clone is a local copy of a repository stored on the developer's computer.

Two common Git remotes are:

- `origin` — the contributor's fork.
- `upstream` — the original repository.

Changes made locally should be pushed to the contributor's fork.

## 3. Branches and Commits

Branches allow changes to be developed separately from the main branch.

For this exercise, a dedicated documentation branch is used to keep the practice work isolated.

A commit records a set of changes along with a message explaining their purpose. Commit messages should be short and meaningful.

## 4. Contribution Workflow

The basic collaboration process is:

1. Fork the original repository.
2. Clone the personal fork.
3. Create a separate working branch.
4. Make the required documentation changes.
5. Review the changes locally.
6. Stage and commit the relevant file.
7. Push the working branch to the fork.
8. Open a pull request for review.

## 5. Pull Requests and Reviews

A pull request allows contributors to propose changes and receive feedback before those changes are merged.

Reviewers can inspect modified files, leave comments, suggest improvements and discuss concerns.

The contributor can respond to feedback and make further commits when necessary. A pull request should not be merged before the required approval is received.

## 6. Issue Tracking

GitHub Issues are used to record bugs, documentation improvements, feature requests and other development tasks.

An issue can contain a description, labels, assignees and discussions. Pull requests may be associated with relevant issues to maintain a clear history of work.

## 7. Repository Isolation

The following boundaries apply to this practice exercise:

- Work within a personal fork.
- Use a separate documentation branch.
- Modify documentation only.
- Avoid changes to source code and configuration.
- Do not merge the pull request without mentor approval.

## 8. Conclusion

This exercise demonstrates how Git and GitHub support organized collaboration through forks, branches, commits, pull requests and reviews. Maintaining an isolated workflow helps contributors propose changes without directly affecting the original repository.